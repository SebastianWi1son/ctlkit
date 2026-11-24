#!/usr/bin/env python3
"""Prove exact diagnostic expectations from committed independent oracle CSVs."""
from fractions import Fraction as F
from pathlib import Path
import struct
import unittest

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = sorted((ROOT / 'tests/golden/pid_snapshot').glob('*.csv'))


def exact(value):
    # IEEE binary32 conversion independent of ctlkit; reject rounding at every
    # arithmetic node rather than derive a tolerance from the DUT.
    converted = struct.unpack('f', struct.pack('f', float(value)))[0]
    return F.from_float(converted) == value


class DiagnosticGoldenProof(unittest.TestCase):
    def test_fraction_expectations(self):
        count = 0
        covered = set()
        for path in FIXTURES:
            params = {}
            for line in path.read_text().splitlines():
                if line.startswith('# params: '):
                    params = {key: F(value) for key, value in
                              (field.split('=') for field in line[10:].split())}
                if not line or line.startswith('#'):
                    continue
                r = list(map(F, line.split()))
                self.assertEqual(len(r), 48)
                count += 1
                if r[46]:  # Tracking bypasses request/limiter/feedback stages.
                    self.assertTrue(exact(r[29]))
                    covered.add('tracking')
                    continue
                dt = F(1, 1000) if r[44] else r[21]
                pd = r[36] + r[37]
                non_integral = pd + r[40]
                request = non_integral + r[38]
                limited = (min(params['out_upper'], max(params['out_lower'], request))
                           if params['out_enabled'] else request)
                intermediates = [dt, pd, non_integral, request, limited, r[29]]
                correction = F(0)
                if params.get('back_calculation_Tt', 0) > 0 and r[39] != request:
                    difference = r[39] - request
                    denominator = params['back_calculation_Tt'] + dt
                    alpha = dt / denominator
                    correction = alpha * difference
                    intermediates += [difference, denominator, alpha, correction, r[38] + correction]
                    covered.add('feedback')
                candidate = r[38] + correction
                after = (min(params['i_upper'], max(params['i_lower'], candidate))
                         if params['i_enabled'] else candidate)
                self.assertEqual(after, r[29], path.name)
                self.assertTrue(all(exact(v) for v in intermediates), path.name)
                if after != candidate:
                    covered.add('feedback_clamp')
                # The output stage applies only the amplitude range.
                self.assertEqual(r[39], limited, path.name)
                if limited != request:
                    covered.add('output_clamp')
                if r[43]:
                    covered.add('separation')
                if r[45]:
                    covered.add('conditional')
        self.assertGreater(count, 0)
        self.assertTrue({'feedback', 'feedback_clamp', 'output_clamp', 'tracking', 'separation'} <= covered)


if __name__ == '__main__':
    unittest.main()
