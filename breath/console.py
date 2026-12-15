#!/usr/bin/env python3
"""REFLEX Breath console: SSH deployment, monitoring screen, nurse station, bench exercise, replay.

Every interlock decision is made on the target, which also pushes each alarm the moment it
latches. This relay forwards requests and notifies the nurse: the nurse-station page, a desktop
pop-up and an optional webhook. It escalates unanswered alarms to the warden and writes
trace.jsonl, alerts.jsonl, events.json, metadata.json, replay.html and report.html.
The PCA pump is simulated and exists only on screen.
"""
import argparse
from collections import deque
import hashlib
import html
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import queue
import re
import secrets
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
from urllib.parse import parse_qs, urlsplit

ROOT = Path(__file__).resolve().parent
TEMPLATE = ROOT / 'web/console.html'
NURSE = ROOT / 'web/nurse.html'
LEASE = 0.250            # host-side permission lifetime, s: bench choice, not clinical
ESCALATE_S = 30.0        # an alarm nobody has answered escalates from the nurse to the warden, s: bench choice, not clinical
WAVE_KEEP = 25 * 300     # 5 minutes of 25 Hz waveform samples for the browser
COMMANDS = {'begin', 'reset', 'arm', 'ack', 'hold', 'drop', 'delay', 'burst', 'silence',
            'apnea', 'obstruct', 'slow', 'shallow', 'normal', 'press'}
SYNTH_ONLY = {'apnea', 'obstruct', 'slow', 'shallow', 'normal', 'press'}
STATES = ('SETUP', 'READY', 'RUN', 'HOLD')
LABELS = {'begin': 'Monitoring started', 'reset': 'Re-learning the breathing pattern', 'arm': 'Start / Resume', 'ack': 'Acknowledged on screen',
          'hold': 'Manual pause', 'drop': 'Injection · sensor loss', 'delay': 'Injection · delay 6 ms',
          'burst': 'Injection · P20 burst', 'silence': 'Injection · link gap 700 ms', 'apnea': 'Synthetic · apnea',
          'obstruct': 'Synthetic · see-saw breathing', 'slow': 'Synthetic · slow breathing',
          'shallow': 'Synthetic · shallow breathing', 'normal': 'Synthetic · normal breathing',
          'press': 'Bedside button pressed (virtual)'}
clock = time.monotonic


def require(condition, message):
    if not condition:
        raise ValueError(message)


def encode(x):
    return json.dumps(x, separators=(',', ':'), allow_nan=False).replace('<', '\\u003c')


def page(path, **config):
    return path.read_text().replace('/*CONFIG*/', encode(config))


def dashboard(rows=None, token='', meta=None, events=None):
    return page(TEMPLATE, rows=rows, token=token, meta=meta or {}, events=events)


def load_rows(log):
    rows = [json.loads(line) for line in log.read_text().splitlines() if line.strip()]
    require(rows and all(r['mode'] == rows[0]['mode'] and r['state'] in STATES for r in rows), 'Invalid trace')
    return rows


def load_events(folder, rows):
    f = folder / 'events.json'
    return json.loads(f.read_text()) if f.exists() else events_from(rows)


def replay(log, target, meta=None):
    require(not target.exists(), 'Choose a new replay filename')
    rows = load_rows(log)
    target.write_text(dashboard(rows, meta=meta, events=load_events(log.parent, rows)))
    print('Offline replay', target.resolve().as_uri())


def row_events(prev, r):
    """Events a new row adds: the action it answered, and a newly latched pause."""
    out = []
    if r.get('cmd') and r['cmd'] != 'poll':
        text = LABELS.get(r['cmd'], r['cmd'])
        if r.get('refused'):
            text += ' · refused: ' + r['refused']
        out.append(dict(host_ms=r['host_ms'], seq=r['seq'], kind='action', text=text))
    if r['state'] == 'HOLD' and (prev is None or prev['state'] != 'HOLD' or prev.get('reason') != r.get('reason')):
        out.append(dict(host_ms=r['host_ms'], seq=r.get('trip') or r['seq'], kind='hold',
                        text='PUMP PAUSED · ' + (r.get('reason') or 'LINK')))
    if r.get('calib') and prev is not None and not prev.get('calib'):
        out.append(dict(host_ms=r['host_ms'], seq=r['seq'], kind='action',
                        text=f"Breathing pattern learned · {r['calib']['rate']:.0f}/min · see-saw, slow and shallow checks on"))
    if r.get('advisory') and (prev is None or not prev.get('advisory')):
        out.append(dict(host_ms=r['host_ms'], seq=r['seq'], kind='advisory',
                        text='Minor notification · breathing signal flat' if r['advisory'] == 'FLAT' else 'ADVISORY · ' + r['advisory']))
    if r.get('button_stuck') and (prev is None or not prev.get('button_stuck')):
        out.append(dict(host_ms=r['host_ms'], seq=r['seq'], kind='advisory',
                        text='Bedside button reads pressed all the time: check its wiring with the Pi powered off'))
    return out


def add_events(out, new):
    """Append events, folding an identical repeat within 5 s into the first (e.g. repeated refusals)."""
    for e in new:
        last = out[-1] if out else None
        if last and last['text'] == e['text'] and e['host_ms'] - last['host_ms'] < 5000:
            last['repeats'] = last.get('repeats', 1) + 1
            continue
        out.append(e)


def events_from(rows):
    out, prev = [], None
    for r in rows:
        add_events(out, row_events(prev, r))
        prev = r
    return out


class Alerts:
    """Open alarms, who was told, who answered, and escalation. The target decides; this tells people."""

    def __init__(self, out, bed, add_event, url=None, desktop=False):
        self.lock = threading.Lock()
        self.items = []
        self.bed = bed
        self.add_event = add_event
        self.url = url
        self.desktop = bool(desktop and shutil.which('notify-send'))
        self.log = (out / 'alerts.jsonl').open('w', buffering=1)

    def _open(self, kind):
        return next((i for i in reversed(self.items) if i['kind'] == kind and i['resolved_ms'] is None), None)

    def handle(self, a, host_ms):
        with self.lock:
            self.log.write(encode(dict(a, host_ms=host_ms)) + '\n')
            what, kind = a['what'], a['kind']
            item = self._open(kind)
            if what in ('raise', 'advisory'):
                if item:                       # the same alarm seen by both ends (LINK)
                    if a.get('src') != 'console' and item['src'] == 'console':
                        item.update(src='QNX', rx_us=a.get('rx_us'), led_us=a.get('led_us'))
                    return
                item = dict(id=len(self.items) + 1, kind=kind, priority=a['priority'], category=a['category'],
                            text=a['text'], src='console' if a.get('src') == 'console' else 'QNX', seq=a['seq'],
                            raised_ms=host_ms, rx_us=a.get('rx_us'), led_us=a.get('led_us'), level=1,
                            claimed_ms=None, escalated_ms=None, resolved_ms=None, how='',
                            pump='delivering' if what == 'advisory' else 'paused')
                self.items.append(item)
                self.add_event(dict(host_ms=host_ms, seq=a['seq'], kind='alert',
                                    text=f'Nurse notified · {kind} ({item["priority"]} priority)'))
                self._notify(item, 1)
            elif what in ('ack', 'clear'):
                how = ('acknowledged at the bedside button' if a.get('src') == 'button' else
                       'acknowledged on screen' if what == 'ack' else 'breathing recovered')
                if item is None:               # already closed by the state reconcile: keep the better reason
                    item = next((i for i in reversed(self.items) if i['kind'] == kind and i['resolved_ms'] is not None
                                 and host_ms - i['resolved_ms'] < 3000), None)
                    if item:
                        item['how'] = how
                    return
                item.update(resolved_ms=host_ms, how=how)
                self.add_event(dict(host_ms=host_ms, seq=a['seq'], kind='action', text=f'{kind} {how}'))

    def reconcile(self, row, host_ms):
        """Close alarms the target no longer shows (setup restarted, acknowledged)."""
        with self.lock:
            for i in self.items:
                if i['resolved_ms'] is not None or row['seq'] <= i['seq']:   # only rows newer than the alarm
                    continue
                gone = (row.get('advisory') != i['kind']) if i['pump'] == 'delivering' else row['state'] != 'HOLD'
                if gone:
                    i.update(resolved_ms=host_ms, how='cleared')

    def claim(self, ident, host_ms):
        with self.lock:
            item = next((i for i in self.items if i['id'] == ident and i['resolved_ms'] is None), None)
            require(item is not None, 'No such open alarm')
            if item['claimed_ms'] is None:
                item['claimed_ms'] = host_ms
                self.add_event(dict(host_ms=host_ms, seq=item['seq'], kind='action', text=f'Nurse responding · {item["kind"]}'))

    def tick(self, host_ms):
        with self.lock:
            for i in self.items:
                if (i['resolved_ms'] is None and i['claimed_ms'] is None and i['level'] == 1
                        and i['priority'] in ('high', 'medium') and host_ms - i['raised_ms'] >= ESCALATE_S * 1000):
                    i.update(level=2, escalated_ms=host_ms)
                    self.add_event(dict(host_ms=host_ms, seq=i['seq'], kind='alert', text=f'Escalated to warden · {i["kind"]}'))
                    self._notify(i, 2)

    def view(self):
        with self.lock:
            return [dict(i) for i in self.items[-30:]]

    def _notify(self, item, level):
        title = f'{self.bed}: {item["kind"]}' + (' · ESCALATED to warden' if level == 2 else '')
        body = (f'{item["text"]}. Pump {"paused" if item["pump"] == "paused" else "still delivering (advisory)"}. '
                f'{time.strftime("%H:%M:%S")}' + (' · No response in 30 s.' if level == 2 else ''))
        urgent = item['priority'] == 'high' or level == 2
        if self.desktop:
            try:
                subprocess.Popen(['notify-send', '-u', 'critical' if urgent else 'normal', '-a', 'REFLEX Breath', title, body],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError:
                pass
        if self.url:
            threading.Thread(target=webhook, args=(self.url, title, body, urgent), daemon=True).start()


def webhook(url, title, body, urgent):
    """POST to an ntfy-style endpoint (opt-in via --notify-url). Carries no subject name."""
    req = urllib.request.Request(url, data=body.encode(), method='POST',
                                 headers={'Title': title, 'Priority': 'urgent' if urgent else 'default', 'Tags': 'rotating_light'})
    try:
        urllib.request.urlopen(req, timeout=5).close()
    except OSError as exc:
        print('Webhook failed:', exc, file=sys.stderr)


def session_report(rows, meta, target, events=None, alerts=None):
    """One printable page: alarms, events, breathing and QNX timing, from the session files only."""
    require(not target.exists(), 'Choose a new report filename')
    ev = events if events is not None else events_from(rows)
    alerts = alerts or []
    run = [r for r in rows if r['state'] == 'RUN']
    rates = [r['rate'] for r in run if r.get('rate', -1) > 0]
    ipc = sorted(r['ipc'] for r in rows)
    pr = sorted({r['priority'] for r in rows if r.get('priority')})
    calib = next((r['calib'] for r in reversed(rows) if r.get('calib')), None)
    def pct(v, q):
        return v[min(len(v) - 1, int(q * (len(v) - 1)))] if v else None
    def mmss(ms):
        return '—' if ms is None else f'{int(ms // 60000):02d}:{int(ms / 1000 % 60):02d}'
    monitored = sum(min(b['host_ms'] - a['host_ms'], 1000) for a, b in zip(rows, rows[1:]) if a['state'] == 'RUN') / 3.6e6
    resp = [a for a in alerts if a['kind'] in ('APNEA', 'OBSTRUCTION', 'SHALLOW')]
    index = f'{len(resp) / monitored:.0f} per monitored hour ({len(resp)} events in {monitored * 60:.1f} min)' if monitored > 0.01 else 'too little monitored time'
    items = ''.join(f'<tr><td>{mmss(e["host_ms"])}</td><td>{e["seq"]}</td><td>{html.escape(e["text"])}'
                    f'{" (×%d)" % e["repeats"] if e.get("repeats") else ""}</td></tr>' for e in ev)
    arows = ''.join(f'<tr><td>{mmss(a["raised_ms"])}</td><td>{html.escape(a["kind"])}</td><td>{a["priority"]}</td>'
                    f'<td>{"—" if a.get("led_us") is None or a["led_us"] < 0 else "%d µs" % a["led_us"]}</td>'
                    f'<td>{mmss(a["claimed_ms"])}</td><td>{mmss(a["escalated_ms"])}</td>'
                    f'<td>{mmss(a["resolved_ms"])} {html.escape(a["how"])}</td></tr>' for a in alerts)
    cal = (f'<p>Calibration: breathing direction A {calib["dir"][0]:.0f}°, B {calib["dir"][1]:.0f}° from tilt axis 1; swing A {calib["amp"][0]:.2f}°, '
           f'B {calib["amp"][1]:.2f}°; rate {calib["rate"]:.1f}/min; chest–abdomen correlation {calib["corr"]:.2f}'
           f'{" (B polarity flipped)" if calib["flip"] else ""}.</p>') if calib else '<p>No completed calibration in this session.</p>'
    body = f'''<!doctype html><html lang="en"><head><meta charset="utf-8"><title>REFLEX Breath · session report</title>
<style>body{{font:13px/1.45 Arial,sans-serif;color:#111;max-width:820px;margin:24px auto;padding:0 16px}}h1{{font-size:20px;margin:0}}
h2{{font-size:14px;margin:18px 0 6px}}table{{border-collapse:collapse;width:100%}}td,th{{border-bottom:1px solid #ccc;padding:4px 6px;text-align:left}}
.note{{border:1px solid #999;padding:6px 10px;margin:10px 0}}</style></head><body>
<h1>REFLEX Breath · session report</h1>
<p>{html.escape(str(meta.get('mode')))} · {html.escape(str(meta.get('system', '')))} · policy {html.escape(str(meta.get('policy')))} · CPU {meta.get('cpu')} · sensors {html.escape(str(rows[-1].get('imu')))} · bedside {html.escape(str(rows[-1].get('bedside', '—')))} · {len(rows)} snapshots over {rows[-1]['host_ms'] / 1000:.0f} s</p>
<p class="note">Bench demonstrator · simulated pump · not a medical device. Values come from the recorded trace{'' if meta.get('mode') == 'QNX_IMU' else ' of generated (synthetic) breathing, not a person'}.</p>
<h2>Alarms and notifications</h2>
<p>Escalation to the warden after {ESCALATE_S:.0f} s without a response. QNX column: time from detection on the target to the bedside LED being written.</p>
<table><tr><th>Raised</th><th>Alarm</th><th>Priority</th><th>QNX → LED</th><th>Responding</th><th>Escalated</th><th>Resolved</th></tr>{arows or '<tr><td colspan=7>No alarms</td></tr>'}</table>
<h2>Breathing</h2>
<p>Simulated dose {rows[-1].get('dose', 0):.4f} units · rate while delivering: {('median %.1f/min, range %.1f–%.1f' % (pct(sorted(rates), .5), min(rates), max(rates))) if rates else 'none recorded'} · respiratory event index (apnea, see-saw, shallow): {index}</p>
{cal}
<h2>{'QNX timing' if meta.get('mode') != 'HOST_SYNTH' else 'Timing (laptop rehearsal: no QNX scheduling)'}</h2>
<p>Estimator request: median {pct(ipc, .5)} µs, p99 {pct(ipc, .99)} µs, max {ipc[-1] if ipc else '—'} µs · 3 ms misses {rows[-1].get('misses')} of {rows[-1].get('seq')} loops · effective priorities seen {', '.join('P%d' % p for p in pr) or '—'} · interlock evaluation max {rows[-1].get('eval_us', '—')} µs</p>
<h2>Events</h2><table><tr><th>Time</th><th>Loop</th><th>Event</th></tr>{items or '<tr><td colspan=3>No events</td></tr>'}</table>
</body></html>'''
    target.write_text(body)
    print('Session report', target.resolve().as_uri())


def launch(a):
    exe = ROOT / 'build' / ('breath-pi' if a.target else 'breath-host')
    require(exe.is_file(), 'Build the monitor first: bash breath.sh build (Pi) or make -C breath (laptop)')
    # The bench exercise drives the LED but presses the button virtually (the same debounce and press logic
    # on QNX), so a hand on the bench or a miswired button cannot change its result. Live sessions read it.
    button = -1 if getattr(a, 'exercise', None) else a.button
    mode = 'notify' if a.notify_only else 'interlock'
    args = [a.source, a.policy, str(a.cpu), a.device, str(a.led), str(button), mode]
    if not a.target:
        require(args[:3] == ['synth', 'inherit', '0'], 'Laptop mode requires synth inherit 0')
        return [str(exe), *args[:4], '-1', '-1', mode], exe, 'HOST_SYNTH', 'Linux host'
    require(re.fullmatch(r'(?:[\w.]+@)?[A-Za-z0-9][\w.-]*', a.target), 'Use an SSH alias or user@hostname')
    require(re.fullmatch(r'/dev/i2c[0-9]+', a.device), 'Expected /dev/i2cN')
    ssh = ['ssh', '-T', '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2', a.target]
    remote = '/tmp/reflexb-' + secrets.token_hex(10)
    with exe.open('rb') as src:
        out = subprocess.check_output(ssh + [f'uf=$(uname -srm); echo "$uf"; '
            'case "$uf" in *QNX*8.*) ;; *) exit 12;; esac; '
            f'umask 077 && mkdir {remote} && cat > {remote}/m && chmod 700 {remote}/m'],
            stdin=src, text=True).strip()
    require('QNX' in out and '8.' in out, 'Expected a QNX 8 target')
    print('Target', out, 'temporary path', remote, flush=True)
    run = f"trap 'rm -f {remote}/m; rmdir {remote}' EXIT; {remote}/m " + ' '.join(args)
    return ssh + [run], exe, 'QNX_IMU' if a.source == 'imu' else 'QNX_SYNTH', out


NUMERIC = ('angles', 'ipc', 'frame', 'gap', 'rate', 'apnea', 'corr', 'obstr', 'phase', 'dose')


def validate(row, seq, rid, mode, policy):
    require(row['id'] == rid and row['seq'] > seq and row['mode'] == mode and row['policy'] == policy,
            'Request ID, mode or sequence mismatch')
    require(row['state'] in STATES and len(row['angles']) == 4, 'Invalid status')
    values = [*row['angles']] + [row[k] for k in NUMERIC if k != 'angles'] + [v for w in row['wave'] for v in w]
    require(all(isinstance(v, (int, float)) and math.isfinite(v) for v in values), 'Non-finite telemetry')
    if row['state'] == 'RUN' and not row.get('notify'):    # the interlock's promise: RUN only while every check passes
        require(row['valid'] == 1 and not row['reason'] and 0 <= row['ipc'] <= 3000
                and 0 <= row['frame'] <= 15000 and 0 <= row['gap'] <= 35000, 'Invalid RUN packet')


class Session:
    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        self.pending = None
        self.closed = False
        self.last = None
        self.held = False
        self.active = False
        self.until = 0.0
        self.rid = 0
        self.seq = 0
        self.error = ''
        self.waves = []
        self.wbase = 0
        self.events = []
        self.prev_state = None
        self.out = a.out
        self.out.mkdir(parents=True, exist_ok=False)
        cmd, exe, self.mode, system = launch(a)
        self.meta = dict(product='REFLEX Breath', mode=self.mode, policy=a.policy, system=system, cpu=a.cpu,
                         device=a.device if a.source == 'imu' else None, binary=exe.name, bed=a.bed,
                         sha256=hashlib.sha256(exe.read_bytes()).hexdigest(), started=time.strftime('%Y-%m-%dT%H:%M:%S%z'))
        (self.out / 'metadata.json').write_text(encode(self.meta))
        self.log = (self.out / 'trace.jsonl').open('w', buffering=1)
        self.alerts = Alerts(self.out, a.bed, self.add_event, a.notify_url, a.desktop)
        self.notify = a.notify_only     # demo: no pump pauses; a late reply is not a LINK pause
        self.replies = queue.Queue()
        self.ipcs = deque(maxlen=1500)      # estimator request times, about the last 60 s of replies
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        header = self.proc.stdout.readline().strip()
        if header != 'REFLEXB ' + self.mode:
            self.close()
            raise ValueError(f'No monitor handshake ({header!r}). Check the target diagnostics above.')
        self.begin = clock()
        self.reader = threading.Thread(target=self.read, daemon=True)
        self.reader.start()
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def host_ms(self):
        return round((clock() - self.begin) * 1000)

    def add_event(self, e):
        add_events(self.events, [e])

    def read(self):
        """Every line from the target: replies go to the request loop, alerts are handled on arrival."""
        for line in self.proc.stdout:
            if line.startswith('{"alert"'):
                try:
                    alert = json.loads(line)['alert']
                except (ValueError, KeyError):
                    continue
                with self.lock:
                    self.alerts.handle(alert, self.host_ms())
                continue
            self.replies.put(line)
        self.replies.put(None)

    def expire(self, now):
        if self.active and now >= self.until:
            self.held = True
            self.active = False
            self.alerts.handle(dict(what='raise', kind='LINK', priority='medium', category='technical', src='console',
                                    text='Console requests stopped for 250 ms', seq=self.seq), self.host_ms())

    def queue(self, cmd):
        with self.lock:
            self.expire(clock())
            require(cmd in COMMANDS, 'Unknown action')
            require(not self.error and not self.closed, 'Link unavailable')
            require(self.pending is None, 'Action pending')
            require(cmd not in SYNTH_ONLY or self.mode != 'QNX_IMU', 'Synthetic injections are disabled with real sensors')
            require(cmd != 'burst' or self.mode != 'HOST_SYNTH', 'The P20 burst needs native QNX')
            if cmd == 'arm':
                require(not self.held and self.last and self.last['state'] == 'READY' and clock() < self.until,
                        'Wait for a fresh READY')
            self.pending = cmd

    def snapshot(self, since=0):
        with self.lock:
            now = clock()
            self.expire(now)
            base = {'waves': [], 'widx': self.wbase + len(self.waves), 'events': self.events[-200:],
                    'alerts': self.alerts.view(), 'escalate_s': ESCALATE_S, 'bed': self.a.bed}
            if not self.last:
                return dict(base, state='HOLD', stage='', reason=self.error or 'CONNECTING', ttl=0, mode=self.mode)
            r = {k: v for k, v in self.last.items() if k != 'wave'}
            r.update(base)
            start = max(since - self.wbase, 0, len(self.waves) - 1500)
            r['waves'] = [[self.wbase + i, *w] for i, w in enumerate(self.waves[start:], start)]
            r['ttl'] = max(0, int((self.until - now) * 1000))
            r['host_now'] = self.host_ms()
            v = sorted(self.ipcs)
            led = next((a['led_us'] for a in reversed(base['alerts']) if a.get('led_us') is not None and a['led_us'] >= 0), None)
            r['qstats'] = dict(n=len(v), p50=v[len(v) // 2] if v else None, p99=v[int(.99 * (len(v) - 1))] if v else None,
                               led_us=led, uptime_s=round(now - self.begin))
            # Permission matters only while delivering: a lapse between requests in SETUP or READY
            # is not a pause. A latched pause keeps the target's own reason when it has one.
            if self.error or self.held or (not r['ttl'] and r['state'] == 'RUN' and not self.notify):
                r.update(state='HOLD', reason=self.error or r.get('reason') or 'LINK')
            return r

    def record(self, row, cmd, start, now):
        self.expire(now)
        pressed = self.prev_state is not None and row.get('presses', 0) > self.prev_state.get('presses', 0)
        # A late reply latches LINK only when it carries or follows permission (RUN).
        if not self.notify and now - start >= LEASE and (row['state'] == 'RUN' or self.active):
            if not self.held:
                self.alerts.handle(dict(what='raise', kind='LINK', priority='medium', category='technical', src='console',
                                        text='Console requests stopped for 250 ms', seq=row['seq']), self.host_ms())
            self.held = True
        elif ((cmd in ('ack', 'begin', 'reset') and row['state'] in ('READY', 'SETUP'))
              or (pressed and row.get('press_act') in ('acknowledge', 'start', 'resume'))):
            self.held = False     # acknowledged on screen or at the bedside
        self.until = start + LEASE
        self.active = row['state'] == 'RUN' and not self.held and not self.notify
        host_ms = round((now - self.begin) * 1000)
        self.last = dict(row, host_ms=host_ms, rtt=round((now - start) * 1000, 2), cmd=cmd,
                         target_state=row['state'], target_reason=row['reason'])
        if self.held:
            self.last.update(state='HOLD', reason=row['reason'] or 'LINK')
        self.ipcs.append(row['ipc'])
        self.waves.extend(row['wave'])
        if len(self.waves) > WAVE_KEEP:
            drop = len(self.waves) - WAVE_KEEP
            del self.waves[:drop]
            self.wbase += drop
        add_events(self.events, row_events(self.prev_state, self.last))
        if pressed:
            self.add_event(dict(host_ms=host_ms, seq=row['seq'], kind='action', text='Bedside button · ' + row.get('press_act', '')))
        self.prev_state = self.last
        self.alerts.reconcile(self.last, host_ms)
        self.alerts.tick(host_ms)
        self.log.write(encode(self.last) + '\n')

    def run(self):
        try:
            while not self.closed:
                with self.lock:
                    cmd = self.pending or 'poll'
                    self.pending = None
                if cmd == 'silence':
                    time.sleep(.7)      # a link interruption without touching the network
                start = clock()
                self.rid += 1
                wire = 'poll' if cmd == 'silence' else cmd
                self.proc.stdin.write(f'{self.rid} {wire}\n')
                self.proc.stdin.flush()
                try:
                    line = self.replies.get(timeout=30)
                except queue.Empty:
                    raise EOFError('no reply for 30 s')
                now = clock()
                if line is None:
                    raise EOFError('monitor ended')
                row = json.loads(line)
                validate(row, self.seq, self.rid, self.mode, self.a.policy)
                self.seq = row['seq']
                with self.lock:
                    self.record(row, cmd, start, now)
                time.sleep(.03)
        except Exception as exc:
            if not self.closed:
                print('Telemetry stopped:', exc, file=sys.stderr)
                with self.lock:
                    self.error = 'OFFLINE'
                    self.held = True
                    if self.last:
                        row = dict(self.last, state='HOLD', reason='OFFLINE', cmd='disconnect', wave=[], host_ms=self.host_ms())
                        self.log.write(encode(row) + '\n')

    def close(self):
        self.closed = True
        if self.proc.poll() is None:
            try:
                self.proc.stdin.close()
                self.proc.wait(timeout=1)
            except (OSError, subprocess.TimeoutExpired):
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait()
        if hasattr(self, 'worker'):
            self.worker.join(timeout=2)
        if hasattr(self, 'reader'):
            self.reader.join(timeout=2)
        self.proc.stdout.close()
        self.log.close()
        self.alerts.log.close()
        (self.out / 'events.json').write_text(encode(self.events))


def serve(session, port, auto_begin=False, open_browser=False):
    token = secrets.token_hex(18)
    monitor = dashboard(token=token, meta=session.meta).encode()
    nurse = page(NURSE, token=token, meta=session.meta).encode()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, status, data, typ='application/json'):
            self.send_response(status)
            self.send_header('Content-Type', typ + '; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('X-Frame-Options', 'DENY')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def allowed(self):
            return self.headers.get('Host') == f'127.0.0.1:{self.server.server_port}'

        def do_GET(self):
            if not self.allowed():
                return self.send(403, b'{}')
            url = urlsplit(self.path)
            if url.path == '/':
                return self.send(200, monitor, 'text/html')
            if url.path == '/nurse':
                return self.send(200, nurse, 'text/html')
            if url.path == '/state':
                try:
                    since = int(parse_qs(url.query).get('w', ['0'])[0])
                except ValueError:
                    since = 0
                return self.send(200, encode(session.snapshot(since)).encode())
            return self.send(404, b'{}')

        def do_POST(self):
            if not self.allowed() or self.headers.get('X-Reflex') != token:
                return self.send(403, b'{}')
            try:
                require(self.path.startswith('/do/'), 'Invalid command')
                cmd = self.path[4:]
                if cmd.startswith('claim/'):
                    require(cmd[6:].isdigit(), 'Invalid alarm')
                    with session.lock:
                        session.alerts.claim(int(cmd[6:]), session.host_ms())
                else:
                    session.queue(cmd)
                self.send(202, b'{}')
            except ValueError as exc:
                self.send(409, encode({'error': str(exc)}).encode())

    server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    base = f'http://127.0.0.1:{server.server_port}'
    print(f'Monitor {base}  ·  Nurse station {base}/nurse  ·  Ctrl+C to finish  ·  {session.out}', flush=True)
    if auto_begin:
        threading.Thread(target=start_setup, args=(session,), daemon=True).start()
    if open_browser and shutil.which('xdg-open') and (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        for url in (base + '/', base + '/nurse'):
            subprocess.Popen(['xdg-open', url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        server.serve_forever()
    finally:
        server.server_close()


def start_setup(s):
    """Start monitoring as soon as the target answers. There is no setup step: the breathing pattern is learned while monitoring."""
    end = clock() + 20
    while clock() < end and not s.closed:
        if s.last:
            try:
                s.queue('begin')
                print('Monitoring started. ' + ('Notify-only: nothing pauses; a breathing signal flat for 10 s sends a minor notification to the nurse station.'
                      if s.notify else 'Apnea checks are on now; see-saw, slow and shallow checks switch on after 3 breaths.'), flush=True)
                return
            except ValueError:
                pass
        time.sleep(.2)


def notify_exercise(s, snap, act, results):
    """Notify-only mode: injected faults never pause anything; a flat breathing signal raises one
    low-priority notification from QNX, which does not escalate, is acknowledged by one bedside
    press and clears when breathing returns."""
    seen = {'hold': 0}

    def watch(pred, timeout):
        end, r = clock() + timeout, {}
        while clock() < end:
            r = snap()
            if r['state'] == 'HOLD' and r.get('reason') not in ('CONNECTING',):
                seen['hold'] += 1
            if pred(r):
                return r, True
            time.sleep(.02)
        return r, False

    def check(name, ok, detail=''):
        results.append(dict(case=name, result='PASS' if ok else 'FAIL', detail=detail))
        print(f"{'PASS' if ok else 'FAIL'}  {name:<40} {detail}", flush=True)

    def flat_alerts():
        return [a for a in snap()['alerts'] if a['kind'] == 'FLAT']

    r, ok = watch(lambda r: r['state'] == 'RUN', 30)
    require(ok and r.get('notify') == 1, 'Notify-only monitoring did not start')
    injections = ['drop', 'delay', 'silence', 'hold'] + (['burst'] if s.mode != 'HOST_SYNTH' else [])
    for cmd in injections:
        act(cmd)
        r, _ = watch(lambda r: False, 2.5)
    others = [a for a in snap()['alerts'] if a['kind'] != 'FLAT']
    check('Injected faults never pause', seen['hold'] == 0 and r['state'] == 'RUN' and not others,
          f"{', '.join(injections)} · state {r['state']} · alerts {len(others)}")
    for spell in (1, 2):
        act('normal')
        watch(lambda r: False, 6)
        before = len(flat_alerts())
        act('apnea')
        t0 = clock()
        r, ok = watch(lambda r: r.get('advisory') == 'FLAT', 16)
        took = clock() - t0
        end, a = clock() + 1, None
        while clock() < end:
            fa = flat_alerts()
            a = fa[-1] if len(fa) > before else None
            if a and a.get('led_us') is not None:
                break
            time.sleep(.02)
        good = ok and a is not None and a['priority'] == 'low' and r['state'] == 'RUN'
        led = a.get('led_us') if a else None
        check(f'Flat signal → minor notification ({spell})', good,
              f"{took:.1f} s after apnea started · priority {a['priority'] if a else '—'} · from {a['src'] if a else '—'}"
              f" · detect→LED {led if led is not None else '—'} µs · state {r['state']}")
        if spell == 1:
            r, _ = watch(lambda r: False, ESCALATE_S + 3)
            a = flat_alerts()[-1] if flat_alerts() else {}
            check('Minor notification does not escalate', a.get('escalated_ms') is None and a.get('resolved_ms') is None
                  and seen['hold'] == 0, f"open {ESCALATE_S + 3:.0f} s · escalated {a.get('escalated_ms') is not None}")
            act('press')
            r, ok = watch(lambda r: (flat_alerts() or [{}])[-1].get('resolved_ms') is not None, 3)
            a = flat_alerts()[-1]
            check('One bedside press acknowledges it', ok and 'bedside' in a.get('how', '') and r['state'] == 'RUN',
                  f"{a.get('how') or 'still open'} · state {r['state']}")
        else:
            act('normal')
            r, ok = watch(lambda r: (flat_alerts() or [{}])[-1].get('resolved_ms') is not None and not r.get('advisory'), 15)
            a = flat_alerts()[-1]
            check('Clears when breathing returns', ok, (a.get('how') or 'still open') + f" · screen advisory {r.get('advisory') or 'none'}")
    check('No pause at any point', seen['hold'] == 0, f"HOLD snapshots {seen['hold']}")


def exercise(s, plan):
    """Automated bench run on synthetic breathing: every alarm, the notification path, the bedside
    button, escalation and the P20 burst. A LINK pause the run did not inject (a Wi-Fi stall) is
    recorded, recovered and the case retried, up to 3 times."""
    results, stalls = [], [0]

    def snap():
        return s.snapshot(10**12)

    def act(cmd):
        while True:
            try:
                s.queue(cmd)
                return
            except ValueError as exc:
                if 'pending' not in str(exc):
                    raise
                time.sleep(.01)

    def wait(pred, timeout):
        end, r = clock() + timeout, {}
        while clock() < end:
            r = snap()
            if pred(r):
                return r, True
            time.sleep(.01)
        return r, False

    def paused(r):
        require(r.get('reason') != 'OFFLINE', 'The monitor went offline')
        return r['state'] == 'HOLD' and r.get('reason') != 'CONNECTING'

    def stalled(r, allow_link):
        return not allow_link and paused(r) and r.get('reason') == 'LINK'

    def start():
        for _ in range(4):
            r, ok = wait(lambda r: r['state'] in ('READY', 'RUN') or paused(r), 70)
            if paused(r):
                if r.get('reason') == 'LINK':
                    stalls[0] += 1
                act('ack')
                wait(lambda r: r['state'] in ('READY', 'SETUP'), 10)
                continue
            end = clock() + 30
            while clock() < end:
                r = snap()
                if r['state'] == 'RUN':
                    return r
                if paused(r):
                    break
                if r['state'] == 'READY' and r.get('ttl'):
                    try:
                        act('arm')
                    except ValueError:
                        pass
                time.sleep(.3)
        raise ValueError('Start was not accepted: ' + str(snap().get('refused')))

    def alert_since(kind, since):
        return next((a for a in snap()['alerts'] if a['kind'] == kind and a['raised_ms'] >= since), None)

    def case(name, inject, pred, timeout, after=None, link=False):
        for attempt in range(3):
            r0 = start()
            if inject in ('obstruct', 'slow', 'shallow'):       # these checks need the learned pattern
                r0, ok = wait(lambda r: r.get('calib') or paused(r), 45)
                if not (ok and r0.get('calib')):
                    if stalled(r0, False):
                        stalls[0] += 1
                        print(f'  {name}: unrequested LINK pause (link stall), retrying', flush=True)
                        act('ack')
                        continue
                    raise ValueError('The breathing pattern was not learned')
            time.sleep(2)
            since = snap().get('host_now', r0['host_ms'])
            act(inject)
            r, ok = wait(lambda r: pred(r) or stalled(r, link), timeout)
            if ok and stalled(r, link) and not pred(r):
                stalls[0] += 1
                print(f'  {name}: unrequested LINK pause (link stall), retrying', flush=True)
                continue
            kind = r.get('reason') or r.get('advisory') or ''
            a, end = None, clock() + 1     # the QNX copy of an alarm the console also saw can trail by a few ms
            while kind and clock() < end:
                a = alert_since(kind, since)
                if a and a.get('led_us') is not None:
                    break
                time.sleep(.02)
            detail = after(r, since) if ok and after else ''
            led = a.get('led_us') if a else None
            line = dict(case=name, result='PASS' if ok else 'FAIL', state=r['state'], reason=kind, attempt=attempt + 1,
                        loop=r.get('trip') or r.get('seq'), request_us=r.get('ipc'), priority=r.get('priority'),
                        alert=bool(a), qnx_led_us=led, qnx_rx_us=a.get('rx_us') if a else None, detail=detail)
            results.append(line)
            print(f"{line['result']}  {name:<26} {r['state']} {kind:<12} alert {'yes' if a else 'no '} "
                  f"detect→LED {led if led is not None else '—'} µs  request {r.get('ipc')} µs  P{r.get('priority')}  {detail}", flush=True)
            if paused(snap()):
                act('ack')
                wait(lambda r: r['state'] in ('READY', 'SETUP'), 10)
            return ok
        results.append(dict(case=name, result='FAIL', detail='three unrequested LINK pauses'))
        print(f'FAIL  {name}: three unrequested LINK pauses', flush=True)
        return False

    def hold(reason):
        return lambda r: r['state'] == 'HOLD' and r.get('reason') == reason

    act('begin')
    if plan == 'notify':
        notify_exercise(s, snap, act, results)
        failed = [r for r in results if r['result'] != 'PASS']
        (s.out / 'exercise.json').write_text(encode(dict(plan='notify', results=results)))
        print(f'Notify-only exercise: {len(results) - len(failed)} of {len(results)} checks passed', flush=True)
        require(not failed, 'Failed: ' + ', '.join(r['case'] for r in failed))
        print('Notify-only exercise complete', flush=True)
        return
    if plan == 'burst':
        start()
        time.sleep(1)
        act('burst')
        if s.a.policy == 'fixed':
            r, ok = wait(hold('DEADLINE'), 5)
        else:
            r, ok = wait(lambda r: r['state'] == 'RUN' and r.get('cmd') == 'burst', 5)
            time.sleep(1)
            ok = ok and snap()['state'] == 'RUN'
        print(f"{'PASS' if ok else 'FAIL'}  burst {s.a.policy}: {r['state']} {r.get('reason') or ''} request {r.get('ipc')} µs P{r.get('priority')}", flush=True)
        require(ok, 'Burst result differs from the prediction')
        print('Burst exercise complete', flush=True)
        return

    def escalated(r, since):
        a = alert_since('APNEA', since)
        end = clock() + ESCALATE_S + 10
        while clock() < end and a and not a['escalated_ms']:
            time.sleep(.2)
            a = alert_since('APNEA', since)
        require(a and a['escalated_ms'], 'APNEA was not escalated')
        return f'escalated to warden after {(a["escalated_ms"] - a["raised_ms"]) / 1000:.1f} s'

    def responded(r, since):
        a = alert_since('OBSTRUCTION', since)
        require(a, 'No OBSTRUCTION alert')
        with s.lock:
            s.alerts.claim(a['id'], s.host_ms())
        return 'nurse responding recorded'

    def shallow_clears(r, since):
        act('normal')
        r2, ok = wait(lambda r: not r.get('advisory'), 30)
        require(ok and r2['state'] == 'RUN', 'SHALLOW did not clear')
        return 'pump kept delivering; cleared when breathing recovered'

    def button(r, since):
        n = r.get('acks_button', 0)
        act('press')
        r2, ok = wait(lambda r: r.get('acks_button', 0) > n and r['state'] in ('READY', 'SETUP'), 8)
        require(ok, 'Bedside button did not acknowledge')
        return 'acknowledged by one bedside press'

    def resume(r, since):
        act('press')
        r2, ok = wait(lambda r: r['state'] == 'RUN' and r.get('press_act') == 'resume', 8)
        require(ok, 'A second press did not resume: ' + str(r2.get('press_act')))
        return 'one press stopped the pump, the next resumed it'

    cases = [('APNEA + escalation', 'apnea', hold('APNEA'), 25, escalated),
             ('OBSTRUCTION + response', 'obstruct', hold('OBSTRUCTION'), 25, responded),
             ('BRADYPNEA', 'slow', hold('BRADYPNEA'), 70, None),
             ('SHALLOW advisory', 'shallow', lambda r: r['state'] == 'RUN' and r.get('advisory') == 'SHALLOW', 40, shallow_clears),
             ('Bedside button ack', 'apnea', hold('APNEA'), 25, button),
             ('Bedside button stop/resume', 'press', hold('MANUAL'), 8, resume),
             ('SENSOR', 'drop', hold('SENSOR'), 5, None),
             ('DEADLINE (6 ms delay)', 'delay', hold('DEADLINE'), 5, None)]
    if s.mode != 'HOST_SYNTH':
        if s.a.policy == 'fixed':
            cases.append(('P20 burst (fixed)', 'burst', hold('DEADLINE'), 5, None))
        else:
            cases.append(('P20 burst (inherit)', 'burst', lambda r: r['state'] == 'RUN' and r.get('cmd') == 'burst', 5, None))
    # Last: the deliberate 700 ms silence lets the laptop's Wi-Fi radio doze, and for a while
    # afterwards replies arrive in ~100 ms beacon steps (seen in exercise-inherit-4).
    cases.append(('LINK (700 ms gap)', 'silence', hold('LINK'), 5, None))
    for c in cases:
        try:
            case(*c[:4], after=c[4], link=c[0].startswith('LINK'))
        except ValueError as exc:
            results.append(dict(case=c[0], result='FAIL', detail=str(exc)))
            print(f'FAIL  {c[0]}: {exc}', flush=True)
    failed = [r for r in results if r['result'] != 'PASS']
    (s.out / 'exercise.json').write_text(encode(dict(results=results, unrequested_link_pauses=stalls[0])))
    print(f'Exercise: {len(results) - len(failed)} of {len(results)} cases passed · unrequested LINK pauses (link stalls): {stalls[0]}', flush=True)
    require(not failed, 'Failed: ' + ', '.join(r['case'] for r in failed))
    print('Bench exercise complete', flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--target')
    p.add_argument('--source', choices=['synth', 'probe', 'imu', 'bedside'], default='synth')
    p.add_argument('--device', default='/dev/i2c1')
    p.add_argument('--cpu', type=int, choices=range(4), default=0)
    p.add_argument('--policy', choices=['inherit', 'fixed'], default='inherit')
    p.add_argument('--port', type=int, default=8765)
    p.add_argument('--out', type=Path)
    p.add_argument('--exercise', choices=['full', 'burst', 'notify'])
    p.add_argument('--notify-only', action='store_true',
                   help='demo: nothing pauses the simulated pump; a flat breathing signal sends a minor notification')
    p.add_argument('--replay', type=Path)
    p.add_argument('--led', type=int, default=17, help='bedside LED GPIO (BCM number), -1 for none')
    p.add_argument('--button', type=int, default=27, help='bedside button GPIO (BCM number), -1 for none')
    p.add_argument('--bed', default='Bed 1', help='bed label used in notifications (no patient name is sent)')
    p.add_argument('--notify-url', default=os.environ.get('NOTIFY_URL'), help='optional ntfy-style webhook for phones')
    p.add_argument('--no-desktop', dest='desktop', action='store_false', help='no desktop pop-ups')
    p.add_argument('--auto-begin', action='store_true', help='start setup as soon as the target answers')
    p.add_argument('--open', action='store_true', help='open the monitor and nurse station in the browser')
    a = p.parse_args()
    require(-1 <= a.led <= 27 and -1 <= a.button <= 27 and (a.led < 0 or a.led != a.button), 'GPIO numbers 0-27, -1 for none')
    require(not a.notify_url or re.fullmatch(r'https?://\S+', a.notify_url), 'The notify URL must be http(s)')
    if a.replay:
        meta_path = a.replay.parent / 'metadata.json'
        replay(a.replay, a.out or a.replay.with_suffix('.html'), json.loads(meta_path.read_text()) if meta_path.exists() else None)
        return
    if a.source in ('probe', 'bedside'):
        require(a.target, 'This needs the Pi (--target)')
        cmd, *_ = launch(a)
        subprocess.run(cmd, check=True)
        return
    require(not a.exercise or a.source == 'synth', 'The automated exercise needs synthetic breathing')
    if a.exercise:
        a.desktop, a.notify_url = False, None     # automated runs never pop up or send anything
        if a.exercise == 'notify':
            a.notify_only = True
        require(not (a.notify_only and a.exercise in ('full', 'burst')), 'The full and burst exercises test the pump interlock')
    a.out = a.out or ROOT / 'runs' / time.strftime('session-%Y%m%d-%H%M%S')
    session = Session(a)
    try:
        if a.exercise:
            exercise(session, a.exercise)
        else:
            serve(session, a.port, a.auto_begin, a.open)
    except KeyboardInterrupt:
        pass
    finally:
        session.close()
        if (a.out / 'trace.jsonl').stat().st_size:
            replay(a.out / 'trace.jsonl', a.out / 'replay.html', session.meta)
            session_report(load_rows(a.out / 'trace.jsonl'), session.meta, a.out / 'report.html',
                           session.events, session.alerts.items)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        sys.exit(f'REFLEX Breath: {exc}')
