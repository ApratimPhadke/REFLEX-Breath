"""Signal-check tests on generated signals. Nothing here is a measurement."""
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import unittest

import signalcheck as sc

ROOT = Path(__file__).resolve().parents[1]


def record(rate=12.0, amp_a=0.6, amp_b=1.2, noise=0.02, hold=(30, 45), invert_b=False, breathing=True, seconds=60, seed=3):
    """Rows like raw.csv. The hold freezes the breathing phase, so the angle stays where it was."""
    rnd = random.Random(seed)
    rows, w = [], 2 * math.pi * rate / 60
    for i in range(int(seconds * 100)):
        t = i / 100
        held = hold and hold[0] <= t < hold[1]
        te = hold[0] if held else (t - (hold[1] - hold[0]) if hold and t >= hold[1] else t)
        s = math.sin(w * te) if breathing else 0.0
        b = -s if invert_b else s
        rows.append(dict(t=t, a_pitch=12 + amp_a * s + rnd.gauss(0, noise), a_roll=2 + 0.2 * amp_a * s + rnd.gauss(0, noise),
                         b_pitch=6 + amp_b * b + rnd.gauss(0, noise), b_roll=-3 + 0.2 * amp_b * b + rnd.gauss(0, noise),
                         a_gyro=0.5, b_gyro=0.6, a_ok=1, b_ok=1))
    return rows


class SignalCheck(unittest.TestCase):
    def test_filter_band(self):
        for f, lo, hi in ((0.02, 0, 0.05), (0.2, 0.9, 0.97), (0.5, 0.9, 0.97), (3.0, 0, 0.05)):
            x = [5 + math.sin(2 * math.pi * f * i / 100) for i in range(6000)]
            g = sc.rms(sc.bandpass(x)[1500:4500]) / sc.rms([v - 5 for v in x[1500:4500]])
            self.assertTrue(lo <= g <= hi, (f, g))

    def test_normal_breathing_with_hold_is_go(self):
        result, _ = sc.analyze(record())
        self.assertTrue(result['go'], sc.summary(result))
        for name in 'AB':
            b = result['boards'][name]
            self.assertEqual(b['axis'], 'pitch')
            self.assertAlmostEqual(b['rate_spectral_bpm'], 12.0, delta=0.5)
            self.assertAlmostEqual(b['rate_count_bpm'], 12.0, delta=0.5)
            self.assertTrue(b['hold_visible'], b)
            self.assertGreaterEqual(b['longest_gap_across_hold_s'], 15)
        # Peak-to-peak of a 0.6° sine is 1.2°, less the band-pass gain of about 0.94 at 0.2 Hz.
        self.assertAlmostEqual(result['boards']['A']['amplitude_p2p_deg'], 1.2 * 0.94, delta=0.08)
        self.assertGreater(result['correlation_normal'], 0.9)

    def test_rates_and_polarity(self):
        result, _ = sc.analyze(record(rate=20, invert_b=True))
        self.assertTrue(result['go'])
        self.assertLess(result['correlation_normal'], -0.9)
        for name in 'AB':
            self.assertAlmostEqual(result['boards'][name]['rate_spectral_bpm'], 20, delta=0.6)

    def test_noise_only_is_no_go(self):
        result, _ = sc.analyze(record(breathing=False, noise=0.05))
        self.assertFalse(result['go'])
        self.assertTrue(sc.verdict_reasons(result))

    def test_weak_signal_below_three_times_noise_is_no_go(self):
        # A steady in-band 0.45 Hz wobble on A stays through the hold, so A's signal is only about 2x its floor.
        rows = [dict(r, a_pitch=r['a_pitch'] + 0.3 * math.sin(2 * math.pi * 0.45 * r['t'])) for r in record(noise=0.0)]
        result, _ = sc.analyze(rows)
        self.assertLess(result['boards']['A']['ratio'], 3)
        self.assertTrue(result['boards']['B']['pass'])
        self.assertFalse(result['go'])

    def test_failed_reads_are_interpolated(self):
        rows = record()
        for r in rows[1000:1010]:
            r.update(a_ok=0, a_pitch=0.0, a_roll=0.0)
        result, _ = sc.analyze(rows)
        self.assertEqual(result['boards']['A']['failed_reads'], 10)
        self.assertTrue(result['go'])

    def test_capture_on_laptop_end_to_end(self):
        exe = ROOT / 'build' / 'breath-host'
        self.assertTrue(exe.is_file())
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / 'run'
            proc = subprocess.run([sys.executable, 'capture.py', '--out', str(out)], cwd=ROOT,
                                  capture_output=True, text=True, timeout=120)
            self.assertEqual(proc.returncode, 0, proc.stderr + proc.stdout)
            lines = (out / 'raw.csv').read_text().splitlines()
            self.assertEqual(lines[0], ','.join(sc.COLUMNS))
            self.assertEqual(len(lines), 6001)
            meta = json.loads((out / 'metadata.json').read_text())
            self.assertEqual((meta['mode'], meta['imu'], meta['samples'], meta['complete']), ('HOST_SYNTH', 'synthetic', 6000, True))
            page = (out / 'signal.html').read_text()
            self.assertIn('Not a measurement', page)
            analysis = json.loads((out / 'analysis.json').read_text())
            self.assertTrue(analysis['go'])
            self.assertAlmostEqual(analysis['boards']['A']['rate_spectral_bpm'], 12.0, delta=0.5)
            again = subprocess.run([sys.executable, 'capture.py', '--out', str(out)], cwd=ROOT, capture_output=True, text=True)
            self.assertNotEqual(again.returncode, 0)
            self.assertIn('File exists', again.stderr)


if __name__ == '__main__':
    unittest.main()
