"""Independent inputs/expectations: exact binary32 Fraction + existing Decimal oracle.

No C++ output is read. Exact initial/terminal and constraints are properties;
other numerical budgets are the existing analytic gamma_n budgets, not DUT fits.
"""
from pathlib import Path
import sys
import math
import struct
import random
import argparse
import io
from fractions import Fraction
from decimal import Decimal, localcontext

ROOT = Path(__file__).resolve().parent.parent
parser = argparse.ArgumentParser()
parser.add_argument("--extended", action="store_true", help="full 10k independent scale sweep")
parser.add_argument("--output", type=Path)
parser.add_argument("--check", action="store_true", help="compare committed fixture without rewriting it")
args = parser.parse_args()
sys.path.insert(0, str(ROOT / "oracle"))
from refctl import boundary_profile, boundary_trapezoid

def f32(x):
    return struct.unpack('f', struct.pack('f', float(x)))[0]

def neighbor(x, up):
    if x == 0: return f32(2**-149 if up else -2**-149)
    bits = struct.unpack('I', struct.pack('f', x))[0]
    bits += 1 if (x > 0) == up else -1
    return struct.unpack('f', struct.pack('I', bits))[0]

cases = {}
def add(group, start, target, rate, vmax, accel):
    values = tuple(map(f32, (start, target, rate, vmax, accel)))
    if abs(values[2]) <= values[3]: cases.setdefault(values, group)

for sign in (-1, 1):
    add("n17", 0, sign, sign*.1, .3, .1)
    add("cap30", 0, sign*300, sign*10, 30, 10)
    add("cap30", 0, sign*300, 0, 30, .1)

for vmax in ((.03, .1, .3, 1, 2, 10, 30) if args.extended else (.1, .3, 30)):
    for accel in ((.01, .1, .3, 1, 10) if args.extended else (.1, .3, 10)):
        for start in ((-100, 0, 100, 1000000) if args.extended else (0, 100)):
            for span in ((0, .0001, .01, .1, 1, 10) if args.extended else (0, .01, 1, 10)):
                for sign in (-1, 1):
                    for rate in (0, vmax, -vmax, f32(vmax * .3), -f32(vmax * .3)):
                        add('ordinary', start, f32(start + sign*span), rate, vmax, accel)

# Natural-stop and cruise/triangle boundaries from exact rational areas.
for vmax in ((.03, .3, 1, 30) if args.extended else (.3, 30)):
    for accel in (.1, .3, 10):
        for start in ((0, 10, 1000000) if args.extended else (0, 1000000)):
            for rate in (0, f32(vmax*.3), -f32(vmax*.3), f32(vmax)):
                q0, v0, vm, a = map(Fraction, map(f32, (start, rate, vmax, accel)))
                stops = [q0 + v0*abs(v0)/(2*a)]
                stops += [q0 + sign*(2*vm*vm-v0*v0)/(2*a) for sign in (-1, 1)]
                for target_exact in stops:
                    target = f32(target_exact)
                    for target_neighbor in (neighbor(target, False), target, neighbor(target, True)):
                        add('boundary', start, target_neighbor, rate, vmax, accel)

# Deterministic independent scale sweep; parameters are chosen before running C++.
rng = random.Random(20261009)
for _ in range(2000 if args.extended else 128):
    vmax = f32(rng.uniform(.1, 1)*2**rng.randint(-20, 20))
    accel = f32(rng.uniform(.1, 1)*2**rng.randint(-20, 20))
    rate = f32(vmax*rng.choice((-1, -.9, -.3, 0, .3, .9, 1)))
    natural_span = Fraction(rate)*abs(Fraction(rate))/(2*Fraction(accel))
    full_span = Fraction(vmax)**2/Fraction(accel)
    span = natural_span + rng.choice((-2, -1, -.1, .1, 1, 2))*full_span
    start = rng.choice((0, -100, 100))
    add('scale', start, f32(Fraction(start)+span), rate, vmax, accel)

groups = {}
rows = 0
golden_path = args.output or ROOT / 'tests/golden/trapezoid_rounding/cases.csv'
out = io.StringIO()
for identifier, (values, group) in enumerate(cases.items()):
    start, target, rate, vmax, accel = values
    # Avoid the smallest subnormal around zero: it intentionally belongs to
    # the documented unrepresentable residual domain, not ordinary success.
    if 0 < abs(target-start) < 2**-100: continue
    model = boundary_profile(*values)
    times = model['times']
    with localcontext() as context:
        context.prec = 80
        duration = sum(times)
        samples = {0.0, f32(duration), neighbor(f32(duration), False), neighbor(f32(duration), True)}
        for ratio in (Decimal('.1'), Decimal('.25'), Decimal('.5'), Decimal('.75'), Decimal('.9')):
            samples.add(f32(duration*ratio))
        for edge in (times[0], times[0]+times[1]):
            t = f32(edge)
            samples.update((neighbor(t, False), t, neighbor(t, True)))
        samples = sorted(t for t in samples if t >= 0 and math.isfinite(t))
        dt = f32(duration/128) if duration > 0 else f32(.01)
        # gamma budgets from independent model, including raw terminal check.
        expected_end = boundary_trapezoid(*values, f32(duration)+float(duration)+1)
        tol_pos, tol_rate, tol_time = expected_end[-3:]
    out.write(','.join(map(str, (identifier, *values, dt, 1024, len(samples), tol_pos, tol_rate, tol_time, *map(float, times))))+'\n')
    for elapsed in samples:
        expected = boundary_trapezoid(*values, elapsed)
        out.write(','.join(map(str, (elapsed, *expected[:3], *expected[-3:])))+'\n')
        rows += 1
    groups[group] = groups.get(group, 0)+1
print(f'independent cases={sum(groups.values())}, samples={rows}, groups={groups}')

content = out.getvalue()
if args.check:
    if not golden_path.is_file() or golden_path.read_text() != content:
        raise SystemExit("rounding fixture is missing or differs from independent generator")
    print("rounding fixture byte identity verified")
else:
    golden_path.parent.mkdir(parents=True, exist_ok=True)
    golden_path.write_text(content)
