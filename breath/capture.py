#!/usr/bin/env python3
"""REFLEX Breath step 1: deploy the capture monitor, stream both boards, save raw.csv, analyse.

Board A (0x68) sits on the sternum, board B (0x69) on the upper abdomen. Laptop-only runs use a
software stand-in labelled HOST_SYNTH and are never measurements. Nothing here touches medical
equipment or medication.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import secrets
import subprocess
import sys
import time

import signalcheck

ROOT = Path(__file__).resolve().parent
# Cues follow the owner's protocol: 30 s normal breathing, 15 s hold, then normal breathing.
CUES = [(0, 'Breathe normally'), (30, 'HOLD your breath now'), (45, 'Breathe normally again')]
MIN_ANALYSE_S = 20  # shortest capture worth analysing, s: bench choice, not clinical


def require(ok, message):
    if not ok:
        raise ValueError(message)


def remote_command(a, mode):
    """Upload the AArch64 monitor once, then return the SSH command that runs it with cleanup."""
    exe = ROOT / 'build' / ('breath-pi' if a.target else 'breath-host')
    require(exe.is_file(), f'Build {exe.relative_to(ROOT.parent)} first (bash breath.sh build or make -C breath)')
    args = [mode, 'inherit', str(a.cpu), a.device]
    if not a.target:
        require(a.cpu == 0, 'The laptop stand-in only supports CPU 0')
        return [str(exe), *args], exe, 'Linux host'
    require(re.fullmatch(r'(?:[\w.]+@)?[A-Za-z0-9][\w.-]*', a.target), 'Use an SSH alias or user@hostname')
    require(re.fullmatch(r'/dev/i2c[0-9]+', a.device), 'Expected /dev/i2cN')
    ssh = ['ssh', '-T', '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2', a.target]
    remote = '/tmp/reflexb-' + secrets.token_hex(10)
    with exe.open('rb') as src:
        out = subprocess.check_output(ssh + [
            'uf=$(uname -srm); echo "$uf"; case "$uf" in *QNX*8.*) ;; *) exit 12;; esac; '
            f'umask 077 && mkdir {remote} && cat > {remote}/m && chmod 700 {remote}/m'],
            stdin=src, text=True).strip()
    require('QNX' in out and '8.' in out, 'Expected a QNX 8 target')
    print('Target', out, '· temporary path', remote, flush=True)
    run = f"trap 'rm -f {remote}/m; rmdir {remote}' EXIT; {remote}/m " + ' '.join(args)
    return ssh + [run], exe, out


def probe(a):
    cmd, _, _ = remote_command(a, 'probe')
    return subprocess.run(cmd).returncode


def countdown(seconds):
    for left in range(int(seconds), 0, -1):
        print(f'\rCapture starts in {left:2d} s · lie down, boards taped on, chips facing up ', end='', flush=True)
        time.sleep(1)
    print()


def capture(a):
    out = a.out
    require(out is not None, 'Give --out with a new folder')
    out.mkdir(parents=True, exist_ok=False)
    cmd, exe, system = remote_command(a, 'capture')
    meta = dict(step='breath signal check', system=system, cpu=a.cpu, device=a.device if a.target else None,
                sha256=hashlib.sha256(exe.read_bytes()).hexdigest(), binary=exe.name,
                started=time.strftime('%Y-%m-%dT%H:%M:%S%z'), protocol=CUES)
    if a.lead:
        countdown(a.lead)
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    header = proc.stdout.readline().split()
    if header[:2] != ['REFLEXB', 'CAPTURE'] or len(header) != 5:
        proc.stdin.close()
        proc.wait()
        raise ValueError(f'No capture handshake ({" ".join(header)!r}). Check the target diagnostics above.')
    meta.update(mode=header[2], imu=header[3], planned_s=int(header[4]))
    if meta['mode'] != 'QNX_IMU':
        print('Laptop stand-in: synthetic breathing, not a measurement.', flush=True)
    end, cue, last_note, count = None, 0, -5, 0
    with (out / 'raw.csv').open('w') as raw:
        raw.write(','.join(signalcheck.COLUMNS) + '\n')

        def take(line):
            nonlocal end, cue, last_note, count
            if line.startswith('END'):
                end = line.split()
                return
            fields = line.strip().split(',')
            require(len(fields) == 9, f'Unexpected capture line {line!r}')
            raw.write(line if line.endswith('\n') else line + '\n')
            count += 1
            t = float(fields[0])
            while cue < len(CUES) and t >= CUES[cue][0]:
                print(f'\a\n>>> {t:5.1f} s · {CUES[cue][1]}', flush=True)
                cue += 1
            if t - last_note >= 5:
                last_note = t
                print(f'    {t:5.1f} s · A {float(fields[1]):6.2f}°/{float(fields[2]):6.2f}° · '
                      f'B {float(fields[3]):6.2f}°/{float(fields[4]):6.2f}° · reads ok {fields[7]}{fields[8]}', flush=True)

        try:
            for line in proc.stdout:
                take(line)
                if end:
                    break
        except KeyboardInterrupt:
            print('\nStopping early; keeping what was captured.', flush=True)
            try:
                proc.stdin.write('quit\n')
                proc.stdin.flush()
            except OSError:
                pass
            for line in proc.stdout:
                take(line)
                if end:
                    break
    try:
        proc.stdin.close()
    except OSError:
        pass
    proc.wait(timeout=10)
    if end and len(end) == 4:
        meta.update(samples=int(end[1]), late=int(end[2]), max_gap_us=int(end[3]))
    meta.update(received=count, exit=proc.returncode, complete=bool(end) and count >= meta['planned_s'] * 100)
    (out / 'metadata.json').write_text(json.dumps(meta, indent=1))
    print(f'\nSaved {count} samples to {out / "raw.csv"}', flush=True)
    rows = signalcheck.load(out / 'raw.csv') if count else []
    if not rows or rows[-1]['t'] < MIN_ANALYSE_S:
        print(f'Too short to analyse (under {MIN_ANALYSE_S} s).', file=sys.stderr)
        return 3
    result, series = signalcheck.analyze(rows, a.band)
    (out / 'analysis.json').write_text(signalcheck.dump(result))
    (out / 'signal.html').write_text(signalcheck.page(result, series, meta))
    print(signalcheck.summary(result))
    print('Report', (out / 'signal.html').resolve().as_uri(), flush=True)
    return 0 if meta['complete'] else 4


def analyse_only(a):
    require(a.out is not None and not a.out.exists() and not a.out.with_suffix('.json').exists(), 'Give --out with a new .html path')
    require(0 < a.band[0] < a.band[1] < signalcheck.FS / 2, 'Band must satisfy 0 < LOW < HIGH < 50 Hz')
    folder = a.analyze.parent
    meta_path = folder / 'metadata.json'
    meta = json.loads(meta_path.read_text()) if meta_path.exists() else {}
    rows = signalcheck.load(a.analyze)
    result, series = signalcheck.analyze(rows, a.band)
    a.out.write_text(signalcheck.page(result, series, meta, a.analyze.name))
    a.out.with_suffix('.json').write_text(signalcheck.dump(result))
    print(signalcheck.summary(result))
    print('Report', a.out.resolve().as_uri())
    return 0


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--target', help='SSH alias of the QNX Pi; omit for the laptop stand-in')
    p.add_argument('--device', default='/dev/i2c1')
    p.add_argument('--cpu', type=int, choices=range(4), default=0)
    p.add_argument('--out', type=Path, help='new run folder (capture) or new .html path (--analyze)')
    p.add_argument('--lead', type=int, default=0, help='countdown before capture, s')
    p.add_argument('--probe', action='store_true', help='identity check only')
    p.add_argument('--analyze', type=Path, help='re-analyse an existing raw.csv into a new page')
    p.add_argument('--band', type=float, nargs=2, default=list(signalcheck.BAND), metavar=('LOW_HZ', 'HIGH_HZ'),
                   help='band-pass for the analysis, Hz')
    a = p.parse_args()
    if a.analyze:
        return analyse_only(a)
    if a.probe:
        return probe(a)
    return capture(a)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        sys.exit(f'REFLEX Breath: {exc}')
