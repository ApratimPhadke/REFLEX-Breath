#!/usr/bin/env python3
"""REFLEX Breath step 1: signal-check analysis and report page. Standard library only.

Input is raw.csv from capture.py: t, a_pitch, a_roll, b_pitch, b_roll, a_gyro, b_gyro, a_ok, b_ok.
Board A is the chest (sternum, 0x68) and board B the upper abdomen (0x69).
Every threshold is a bench choice, not clinical. Nothing here is a medical measurement.
"""
import csv
import html
import json
import math
from pathlib import Path

FS = 100.0                # capture rate, Hz: bench choice, not clinical
BAND = (0.1, 1.0)         # breathing band, Hz, 2nd-order Butterworth run forward and backward: bench choice, not clinical
NORMAL = (5.0, 30.0)      # first normal-breathing window analysed, s (skips filter settling): bench choice, not clinical
HOLD = (30.0, 45.0)       # scripted breath hold, s: bench choice, not clinical
NORMAL2 = (48.0, 60.0)    # second normal-breathing window, s: bench choice, not clinical
QUIET_S = 5.0             # noise floor = rms of the quietest stretch this long inside HOLD, s: bench choice, not clinical
HYSTERESIS = 0.30         # turning-point hysteresis, fraction of reference peak-to-peak: bench choice, not clinical
GO_RATIO = 3.0            # signal rms must reach this multiple of the noise floor: bench choice, not clinical
RATE_SEARCH = (4.0, 40.0) # spectral search range, breaths/min: bench choice, not clinical
MIN_BREATHS = 3           # breaths ending in NORMAL needed to call the signal periodic: bench choice, not clinical
GAP_VISIBLE_S = 10.0      # hold is visible if no breath completes for this long across HOLD: bench choice, not clinical

BOARDS = (('a', 'A', 'Chest (sternum, 0x68)'), ('b', 'B', 'Upper abdomen (0x69)'))
COLUMNS = ['t', 'a_pitch', 'a_roll', 'b_pitch', 'b_roll', 'a_gyro', 'b_gyro', 'a_ok', 'b_ok']


def load(path):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows or list(rows[0]) != COLUMNS:
        raise ValueError(f'{path}: expected columns {",".join(COLUMNS)}')
    return [{k: float(v) for k, v in r.items()} for r in rows]


def uniform(rows, key, ok, n):
    """Linear interpolation onto a 100 Hz grid, skipping samples whose board read failed."""
    pts = [(r['t'], r[key]) for r in rows if r[ok] == 1 and math.isfinite(r[key])]
    if len(pts) < 2:
        return [0.0] * n
    out, j = [], 0
    for k in range(n):
        t = k / FS
        while j + 1 < len(pts) and pts[j + 1][0] <= t:
            j += 1
        if t <= pts[0][0]:
            out.append(pts[0][1])
        elif j + 1 >= len(pts):
            out.append(pts[-1][1])
        else:
            (t0, y0), (t1, y1) = pts[j], pts[j + 1]
            out.append(y0 + (y1 - y0) * (t - t0) / (t1 - t0) if t1 > t0 else y0)
    return out


def biquad(kind, f0):
    """RBJ cookbook 2nd-order Butterworth section (Q = 1/sqrt 2)."""
    w = 2 * math.pi * f0 / FS
    c, al = math.cos(w), math.sin(w) / math.sqrt(2)
    b = [(1 - c) / 2, 1 - c, (1 - c) / 2] if kind == 'low' else [(1 + c) / 2, -(1 + c), (1 + c) / 2]
    a0 = 1 + al
    return [v / a0 for v in b], (-2 * c / a0, (1 - al) / a0)


def run(section, x):
    (b0, b1, b2), (a1, a2) = section
    x1 = x2 = y1 = y2 = 0.0
    out = []
    for v in x:
        y = b0 * v + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
        x2, x1, y2, y1 = x1, v, y1, y
        out.append(y)
    return out


def bandpass(x, band=BAND):
    """Zero-phase band-pass with odd reflection padding (like filtfilt)."""
    return zero_phase(x, [biquad('high', band[0]), biquad('low', band[1])])


def lowpass(x, f0):
    return zero_phase(x, [biquad('low', f0)])


def zero_phase(x, sections):
    if len(x) < 3:
        return [0.0] * len(x)
    pad = min(len(x) - 1, int(10 * FS))
    ext = [2 * x[0] - v for v in x[pad:0:-1]] + list(x) + [2 * x[-1] - v for v in x[-2:-pad - 2:-1]]
    base = ext[0]
    ext = [v - base for v in ext]
    for _ in range(2):
        for s in sections:
            ext = run(s, ext)
        ext.reverse()
    low_only = all(sec[0][1] > 0 for sec in sections)   # a low-pass keeps DC: restore the offset
    return [v + base for v in ext[pad:pad + len(x)]] if low_only else ext[pad:pad + len(x)]


def window(x, span):
    return x[int(span[0] * FS):int(span[1] * FS)]


def rms(x):
    return math.sqrt(sum(v * v for v in x) / len(x)) if x else 0.0


def quietest(x, span, length=QUIET_S):
    seg, k = window(x, span), int(length * FS)
    if len(seg) < k:
        return rms(seg), span[0]
    best, at, acc = None, 0, sum(v * v for v in seg[:k])
    for i in range(len(seg) - k + 1):
        if i:
            acc += seg[i + k - 1] ** 2 - seg[i - 1] ** 2
        if best is None or acc < best:
            best, at = acc, i
    return math.sqrt(max(best, 0.0) / k), span[0] + at / FS


def turning_points(x, ref):
    """Troughs and peaks with hysteresis. A breath is trough -> peak -> trough."""
    h = HYSTERESIS * ref
    troughs, peaks = [], []
    seek_trough, lo, lo_i, hi, hi_i = True, x[0], 0, x[0], 0
    for i, v in enumerate(x):
        if seek_trough:
            if v < lo:
                lo, lo_i = v, i
            elif v > lo + h:
                troughs.append(lo_i)
                seek_trough, hi, hi_i = False, v, i
        else:
            if v > hi:
                hi, hi_i = v, i
            elif v < hi - h:
                peaks.append(hi_i)
                seek_trough, lo, lo_i = True, v, i
    return troughs, peaks


def breaths(x, ref):
    """Completed breaths as (start trough, peak, end trough) sample indices."""
    troughs, peaks = turning_points(x, ref)
    out = []
    for t0, t1 in zip(troughs, troughs[1:]):
        inside = [p for p in peaks if t0 < p < t1]
        if inside:
            out.append((t0, max(inside, key=lambda p: x[p]), t1))
    return out


def spectrum(x, span):
    """Hann-windowed DFT power on a 0.1 breaths/min grid, from the 10 Hz decimated band-passed signal."""
    seg = window(x, span)[::10]
    n = len(seg)
    if n < 20:
        return [], None
    mean = sum(seg) / n
    seg = [(v - mean) * (0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1))) for i, v in enumerate(seg)]
    grid, power = [], []
    steps = int(round((RATE_SEARCH[1] - RATE_SEARCH[0]) * 10))
    for k in range(steps + 1):
        bpm = RATE_SEARCH[0] + k / 10
        w = 2 * math.pi * bpm / 60 / 10.0
        re = sum(v * math.cos(w * i) for i, v in enumerate(seg))
        im = sum(v * math.sin(w * i) for i, v in enumerate(seg))
        grid.append(bpm)
        power.append(re * re + im * im)
    peak = max(range(len(power)), key=power.__getitem__)
    return list(zip(grid, power)), grid[peak]


def pearson(x, y):
    n = min(len(x), len(y))
    if n < 2:
        return 0.0
    mx, my = sum(x[:n]) / n, sum(y[:n]) / n
    sxy = sum((a - mx) * (b - my) for a, b in zip(x, y))
    sxx = sum((a - mx) ** 2 for a in x[:n])
    syy = sum((b - my) ** 2 for b in y[:n])
    return sxy / math.sqrt(sxx * syy) if sxx > 0 and syy > 0 else 0.0


def median(v):
    v = sorted(v)
    if not v:
        return None
    m = len(v) // 2
    return v[m] if len(v) % 2 else (v[m - 1] + v[m]) / 2


def analyze(rows, band=BAND):
    duration = rows[-1]['t'] if rows else 0.0
    n = int(duration * FS) + 1
    result = {'samples': len(rows), 'duration_s': round(duration, 2), 'band_hz': list(band), 'boards': {}, 'windows': {
        'normal': NORMAL, 'hold': HOLD, 'normal2': NORMAL2, 'quiet_s': QUIET_S}}
    series = {}
    for key, name, place in BOARDS:
        ok = key + '_ok'
        raw = {axis: uniform(rows, f'{key}_{axis}', ok, n) for axis in ('pitch', 'roll')}
        bp = {axis: bandpass(raw[axis], band) for axis in raw}
        var = {axis: rms(window(bp[axis], NORMAL)) for axis in bp}
        axis = max(var, key=var.get)
        x = bp[axis]
        signal = var[axis]
        noise, quiet_at = quietest(x, (HOLD[0] + 1, HOLD[1]))
        ref = 2 * math.sqrt(2) * signal
        found = breaths(x, ref) if signal > 0 else []
        in_normal = [b for b in found if NORMAL[0] * FS <= b[2] <= NORMAL[1] * FS]   # breaths ending in the window
        intervals = [(b1[2] - b0[2]) / FS for b0, b1 in zip(in_normal, in_normal[1:])]   # end to end, inside the window
        p2p = [x[b[1]] - (x[b[0]] + x[b[2]]) / 2 for b in in_normal]
        ends = [b[2] for b in found]
        gaps = [((e1 - e0) / FS, e0 / FS, e1 / FS) for e0, e1 in zip(ends, ends[1:])]
        hold_gaps = [g for g in gaps if g[1] < HOLD[1] and g[2] > HOLD[0]]
        longest = max(hold_gaps, default=None)
        spec, peak = spectrum(x, NORMAL)
        above = [r - l for r, l in zip(raw[axis], lowpass(raw[axis], band[1]))]
        gyro = [r[key + '_gyro'] for r in rows if r[ok] == 1]
        hold_gyro = [r[key + '_gyro'] for r in rows if r[ok] == 1 and HOLD[0] + 1 <= r['t'] < HOLD[1]]
        ratio = signal / noise if noise > 0 else float('inf')
        periodic = peak is not None and len(in_normal) >= MIN_BREATHS
        result['boards'][name] = {
            'place': place,
            'axis': axis,
            'band_rms_deg': {k: round(v, 4) for k, v in var.items()},
            'amplitude_p2p_deg': round(median(p2p), 3) if p2p else None,
            'signal_rms_deg': round(signal, 4),
            'noise_floor_rms_deg': round(noise, 4),
            'noise_floor_at_s': round(quiet_at, 1),
            'ratio': round(ratio, 1) if math.isfinite(ratio) else None,
            'rate_spectral_bpm': peak,
            'rate_count_bpm': round(60 / (sum(intervals) / len(intervals)), 1) if intervals else None,
            'breaths_in_normal': len(in_normal),
            'breaths_total': len(found),
            'longest_gap_across_hold_s': round(longest[0], 1) if longest else None,
            'longest_gap_span_s': [round(longest[1], 1), round(longest[2], 1)] if longest else None,
            'hold_visible': bool(longest and longest[0] >= GAP_VISIBLE_S),
            'above_band_rms_deg': round(rms(above[int(FS):-int(FS)] or above), 4),
            'gyro_median_dps': round(median(gyro), 2) if gyro else None,
            'gyro_hold_median_dps': round(median(hold_gyro), 2) if hold_gyro else None,
            'gyro_max_dps': round(max(gyro), 1) if gyro else None,
            'failed_reads': sum(1 for r in rows if r[ok] != 1),
            'periodic': periodic,
            'pass': periodic and ratio >= GO_RATIO,
        }
        series[name] = {'raw': raw, 'bp': bp, 'axis': axis, 'spectrum': spec, 'peak': peak,
                        'troughs': [b[2] for b in found]}
    a, b = series['A'], series['B']
    result['correlation_normal'] = round(pearson(window(a['bp'][a['axis']], NORMAL), window(b['bp'][b['axis']], NORMAL)), 3)
    result['go'] = all(v['pass'] for v in result['boards'].values())
    return result, series


def verdict_reasons(result):
    out = []
    for name, v in result['boards'].items():
        if not v['periodic']:
            out.append(f'{name}: fewer than {MIN_BREATHS} breaths detected in {NORMAL[0]:g}-{NORMAL[1]:g} s')
        if v['ratio'] is not None and v['ratio'] < GO_RATIO:
            out.append(f'{name}: signal is {v["ratio"]}× the noise floor, below {GO_RATIO:g}×')
    return out


# ---------------------------------------------------------------- report page
COLORS = {'A': '#90bbff', 'B': '#65e5bf'}


def fmt(v, unit='', digits=2):
    if v is None:
        return '—'
    return f'{v:.{digits}f}{unit}' if isinstance(v, float) else f'{v}{unit}'


def polyline(points, color, width, opacity=1.0):
    d = ' '.join(f'{x:.1f},{y:.1f}' for x, y in points)
    return f'<polyline fill="none" stroke="{color}" stroke-width="{width}" stroke-opacity="{opacity}" points="{d}"/>'


def chart(lines, duration, height=170, marks=(), unit='°', title='', w=900):
    """lines: list of (values at 100 Hz, color, width, opacity, label)."""
    h, left, top, bottom = height, 46, 10, 22
    vals = [v for vs, *_ in lines for v in vs[int(FS):-int(FS)] or vs]
    span = max(1e-3, max(abs(v) for v in vals) * 1.15) if vals else 1
    x = lambda t: left + (w - left - 8) * t / max(duration, 1e-9)
    y = lambda v: top + (h - top - bottom) * (0.5 - v / (2 * span))
    out = [f'<svg viewBox="0 0 {w} {h}" role="img" aria-label="{html.escape(title)}">']
    out.append(f'<rect x="{x(HOLD[0]):.1f}" y="{top}" width="{x(HOLD[1]) - x(HOLD[0]):.1f}" height="{h - top - bottom}" fill="#f2c77c" fill-opacity=".08"/>')
    out.append(f'<text x="{x(HOLD[0]) + 4:.1f}" y="{top + 12}" class="ax">hold 30–45 s</text>')
    for v in (-span * .8, 0, span * .8):
        out.append(f'<line x1="{left}" x2="{w - 8}" y1="{y(v):.1f}" y2="{y(v):.1f}" stroke="#2c394b"/>')
        out.append(f'<text x="{left - 6}" y="{y(v) + 4:.1f}" text-anchor="end" class="ax">{v:+.2f}{unit}</text>')
    for t in range(0, int(duration) + 1, 10):
        out.append(f'<text x="{x(t):.1f}" y="{h - 6}" text-anchor="middle" class="ax">{t} s</text>')
    for vs, color, width, opacity, _ in lines:
        out.append(polyline([(x(i / FS), y(v)) for i, v in enumerate(vs) if i % 10 == 0], color, width, opacity))
    for i in marks:
        out.append(f'<line x1="{x(i / FS):.1f}" x2="{x(i / FS):.1f}" y1="{h - bottom - 8}" y2="{h - bottom}" stroke="#edf3fb" stroke-opacity=".7"/>')
    out.append('</svg>')
    return ''.join(out)


def spectrum_chart(spec, peak, color):
    if not spec:
        return '<p>Not enough data for a spectrum.</p>'
    w, h, left, bottom = 420, 150, 10, 22
    top_p = max(p for _, p in spec) or 1
    x = lambda bpm: left + (w - left - 10) * (bpm - RATE_SEARCH[0]) / (RATE_SEARCH[1] - RATE_SEARCH[0])
    y = lambda p: 8 + (h - 8 - bottom) * (1 - p / top_p)
    out = [f'<svg viewBox="0 0 {w} {h}" role="img" aria-label="Breathing spectrum">']
    for bpm in range(int(RATE_SEARCH[0]) + 1, int(RATE_SEARCH[1]) + 1, 5):
        out.append(f'<text x="{x(bpm):.1f}" y="{h - 6}" text-anchor="middle" class="ax">{bpm}</text>')
    out.append(polyline([(x(b), y(p)) for b, p in spec], color, 2))
    out.append(f'<line x1="{x(peak):.1f}" x2="{x(peak):.1f}" y1="8" y2="{h - bottom}" stroke="#f2c77c" stroke-dasharray="4 3"/>')
    out.append(f'<text x="{min(x(peak) + 5, w - 110):.1f}" y="20" class="ax gold">{peak:.1f} / min</text></svg>')
    return ''.join(out)


def page(result, series, meta, raw_name='raw.csv'):
    synthetic = meta.get('mode') != 'QNX_IMU'
    duration = result['duration_s']
    go = result['go']
    reasons = verdict_reasons(result)
    rows_html = []
    labels = [('Axis used (larger band-passed rms)', 'axis', ''), ('Breathing amplitude, median peak-to-peak', 'amplitude_p2p_deg', '°'),
              ('Signal rms, 5–30 s', 'signal_rms_deg', '°'), ('Noise floor rms, quietest 5 s of the hold', 'noise_floor_rms_deg', '°'),
              ('Signal / noise floor', 'ratio', '×'), ('Dominant rate, spectrum 5–30 s', 'rate_spectral_bpm', ' /min'),
              ('Rate from breath count, 5–30 s', 'rate_count_bpm', ' /min'), ('Breaths ending in 5–30 s', 'breaths_in_normal', ''),
              ('Longest interval without a breath, across the hold', 'longest_gap_across_hold_s', ' s'),
              ('Breath-hold gap visible (≥ 10 s)', 'hold_visible', ''), ('Above-band content rms (>1 Hz)', 'above_band_rms_deg', '°'),
              ('Gyro magnitude, median at rest in the hold', 'gyro_hold_median_dps', ' °/s'), ('Gyro magnitude, max', 'gyro_max_dps', ' °/s'),
              ('Failed reads', 'failed_reads', '')]
    for label, key, unit in labels:
        cells = []
        for name in ('A', 'B'):
            v = result['boards'][name][key]
            if isinstance(v, bool):
                text = 'yes' if v else 'no'
            elif key in ('noise_floor_rms_deg', 'signal_rms_deg', 'above_band_rms_deg'):
                text = fmt(v, unit, 3)
            elif key in ('rate_spectral_bpm', 'rate_count_bpm', 'ratio', 'longest_gap_across_hold_s'):
                text = fmt(v, unit, 1)
            else:
                text = fmt(v, unit)
            cells.append(f'<td>{html.escape(text)}</td>')
        rows_html.append(f'<tr><th>{label}</th>{"".join(cells)}</tr>')
    boards_html = []
    for key, name, place in BOARDS:
        s = series[name]
        other = 'roll' if s['axis'] == 'pitch' else 'pitch'
        bp_chart = chart([(s['bp'][other], '#9dafc2', 1, .45, other), (s['bp'][s['axis']], COLORS[name], 2, 1, s['axis'])],
                         duration, marks=s['troughs'], title=f'Board {name} band-passed')
        base = {ax: sum(window(v, (0, 5))) / max(1, len(window(v, (0, 5)))) for ax, v in s['raw'].items()}
        raw_chart = chart([([v - base[other] for v in s['raw'][other]], '#9dafc2', 1, .45, other),
                           ([v - base[s['axis']] for v in s['raw'][s['axis']]], COLORS[name], 1.5, 1, s['axis'])],
                          duration, height=150, title=f'Board {name} raw', w=470)
        b = result['boards'][name]
        boards_html.append(f'''<section><div class="row"><h2><span style="color:{COLORS[name]}">Board {name}</span> · {html.escape(place)}</h2>
<small>{'PASS' if b['pass'] else 'FAIL'} · {fmt(b['ratio'], '×', 1)} noise floor</small></div>
<p class="key"><span style="color:{COLORS[name]}">━ {s['axis']} (used)</span> <span class="muted">━ {other}</span> · ticks mark detected breath ends · {result['band_hz'][0]:g}–{result['band_hz'][1]:g} Hz band-pass</p>
{bp_chart}
<div class="split"><div><small>Raw angle, change from the first 5 s</small>{raw_chart}</div>
<div><small>Spectrum, 5–30 s</small>{spectrum_chart(s['spectrum'], s['peak'], COLORS[name])}</div></div></section>''')
    banner = ('<p class="banner">Synthetic laptop data generated in software. Not a measurement.</p>' if synthetic else
              '<p class="banner measured">Measured on the Pi from both boards. Bench signal check, not a clinical measurement.</p>')
    meta_bits = ' · '.join(html.escape(str(x)) for x in (meta.get('mode'), meta.get('imu'), meta.get('system', ''), f"CPU {meta.get('cpu')}",
                                                          f"{result['samples']} samples over {duration:g} s",
                                                          f"late loops {meta.get('late', '—')}", f"max gap {meta.get('max_gap_us', '—')} µs"))
    return f'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>REFLEX Breath · signal check</title>
<style>
*{{box-sizing:border-box}}:root{{--bg:#0b1018;--card:#111b27;--ink:#edf3fb;--sub:#9dafc2;--line:#2c394b;--green:#65e5bf;--red:#ff927c;--gold:#f2c77c;color-scheme:dark}}
body{{margin:0;background:var(--bg);color:var(--ink);font:14px/1.45 "Open Sans",Arial,sans-serif}}
main{{max-width:1100px;margin:auto;padding:18px 3vw 30px}}
h1{{font-size:clamp(22px,2.3vw,30px);letter-spacing:-.5px;margin:0 0 4px;font-weight:650}}h2{{font-size:16px;margin:0;font-weight:600}}
p{{color:var(--sub);margin:4px 0}}small,.ax,code,td{{font-family:"Liberation Mono",monospace;font-variant-numeric:tabular-nums}}
small{{letter-spacing:1px;text-transform:uppercase;font-size:11px;color:var(--sub)}}
section{{background:var(--card);border:1px solid var(--line);border-radius:13px;padding:16px 18px;margin-top:14px}}
.row{{display:flex;justify-content:space-between;align-items:baseline;flex-wrap:wrap;gap:8px}}
.verdict{{font-size:26px;font-weight:700;letter-spacing:-.5px}}.go{{color:var(--green)}}.nogo{{color:var(--red)}}
.banner{{color:var(--gold);border:1px solid #625332;background:#2b261d;border-radius:7px;padding:8px 12px;margin-top:10px}}
.banner.measured{{color:var(--green);border-color:#2d5c4e;background:#12261f}}
table{{border-collapse:collapse;width:100%;margin-top:8px}}th,td{{text-align:left;padding:6px 8px;border-top:1px solid var(--line);font-weight:400}}
th{{color:var(--sub)}}td{{text-align:right}}thead th{{color:var(--ink);font-weight:600;text-align:right}}thead th:first-child{{text-align:left}}
svg{{width:100%;height:auto;display:block;margin-top:6px}}.ax{{fill:#99abbc;font-size:11px}}.gold{{fill:var(--gold)}}
.key{{font-size:12px}}.muted{{color:#9dafc2;opacity:.7}}
.split{{display:grid;grid-template-columns:1fr 1fr;gap:16px;margin-top:10px}}
@media(max-width:760px){{.split{{grid-template-columns:1fr}}th,td{{padding:5px 4px;font-size:12px}}}}
</style></head><body><main>
<h1>REFLEX Breath · signal check</h1>
<p>{meta_bits}</p>
{banner}
<section><div class="row"><span class="verdict {'go' if go else 'nogo'}">{'GO' if go else 'NO-GO'}</span>
<small>Rule: both boards periodic and at least {GO_RATIO:g}× the noise floor</small></div>
{''.join(f'<p>{html.escape(r)}</p>' for r in reasons) or '<p>Both boards show a periodic breathing signal above the noise floor.</p>'}
<p>Band-pass {result['band_hz'][0]:g}–{result['band_hz'][1]:g} Hz, run forward and backward. Protocol: breathe normally 0–30 s, hold 30–45 s, breathe normally 45–60 s. Chest–abdomen correlation 5–30 s: <code>{result['correlation_normal']:+.2f}</code>.</p>
<table><thead><tr><th>Board</th><th style="color:{COLORS['A']}">A · chest</th><th style="color:{COLORS['B']}">B · abdomen</th></tr></thead><tbody>{''.join(rows_html)}</tbody></table>
<p>Noise floor is the band-passed rms over the quietest {QUIET_S:g} s inside 31–45 s. Amplitude is the median trough-to-peak-to-trough size of breaths detected with {HYSTERESIS:.0%} hysteresis. All limits are bench choices, not clinical. Data: {html.escape(raw_name)}.</p>
</section>
{''.join(boards_html)}
</main></body></html>
'''


def write(raw_path, out_html, meta):
    rows = load(raw_path)
    result, series = analyze(rows)
    Path(out_html).write_text(page(result, series, meta, Path(raw_path).name))
    return result


def summary(result):
    lines = []
    for name, v in result['boards'].items():
        lines.append(f"Board {name} · {v['place']}: axis {v['axis']} · amplitude {fmt(v['amplitude_p2p_deg'], '° p2p', 2)} · "
                     f"signal {fmt(v['signal_rms_deg'], '° rms', 3)} · noise floor {fmt(v['noise_floor_rms_deg'], '° rms', 3)} · "
                     f"{fmt(v['ratio'], '×', 1)} · rate {fmt(v['rate_spectral_bpm'], '/min', 1)} spectral, "
                     f"{fmt(v['rate_count_bpm'], '/min', 1)} counted ({v['breaths_in_normal']} breaths) · "
                     f"hold gap {fmt(v['longest_gap_across_hold_s'], ' s', 1)} {'visible' if v['hold_visible'] else 'not visible'}")
    lines.insert(0, f"Band {result['band_hz'][0]:g}-{result['band_hz'][1]:g} Hz")
    lines.append(f"Chest-abdomen correlation 5-30 s: {result['correlation_normal']:+.2f}")
    lines.append('Verdict: ' + ('GO' if result['go'] else 'NO-GO · ' + '; '.join(verdict_reasons(result))))
    return '\n'.join(lines)


def dump(result):
    return json.dumps(result, indent=1, allow_nan=False)
