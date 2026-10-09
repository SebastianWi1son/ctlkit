#!/usr/bin/env python3
"""ctlkit 唯一 oracle —— 独立参考实现。

定位与规矩见 oracle/README.md。三条铁律：
  · 本文件**不读、不调** inc/ 下的 C++ 源码（异源）；
  · 只按 docs/public/spec/*.md 的公式与语义重写（同规范、不同实现）；
  · 测试（tests/）不调用本文件 —— 只读 gen_golden.py 产出的 tests/golden/*.csv。

精度模式：
  · float64（默认）—— 期望值的主源；
  · float32        —— 仅用于【推导容差】：同算法在同精度下的自身偏差上界。

外借的尺子（验证本 oracle 用，见 validate_oracle.py）：
  · scipy.signal.lfilter —— LPF 与 PID 线性部分的教科书式独立实现；
  · fractions.Fraction   —— 精确有理数，包含钳位/分离等非线性路径的算术真值。
"""

import numpy as np
from decimal import Decimal, localcontext
from fractions import Fraction

F64 = np.float64
F32 = np.float32
FLOAT_MAX = float(np.finfo(np.float32).max)  # Exact IEEE binary32 upper bound.


def boundary_profile(start, target, rate, rate_max, accel_max):
    """Independent exact stopping-position/energy model, evaluated at 80 digits."""
    q0, q1, v0, vmax, amax = map(Fraction, (start, target, rate, rate_max, accel_max))
    stopping_position = q0 + v0 * abs(v0) / (2 * amax)
    direction = 1 if q1 >= stopping_position else -1
    distance, initial_rate = direction * (q1-q0), direction * v0
    energy_peak = amax * distance + initial_rate**2 / 2
    with localcontext() as context:
        context.prec = 80
        dec = lambda q: Decimal(q.numerator) / Decimal(q.denominator)
        peak = dec(min(energy_peak, vmax**2)).sqrt()
        acceleration = direction * dec(amax)
        duration_accel = (peak-dec(initial_rate)) / dec(amax)
        distance_ramps = (vmax**2-initial_rate**2)/(2*amax) + vmax**2/(2*amax)
        duration_cruise = dec((distance-distance_ramps)/vmax) if energy_peak > vmax**2 else Decimal(0)
        duration_brake = peak / dec(amax)
        return dict(start=dec(q0), target=dec(q1), rate=dec(v0), accel=acceleration,
                    peak=peak, energy_peak=energy_peak, direction=direction,
                    times=(duration_accel, duration_cruise, duration_brake))


def boundary_trapezoid(start, target, rate, rate_max, accel_max, elapsed):
    """Area integration plus analytic binary32 forward-error budgets; no DUT data."""
    profile = boundary_profile(start, target, rate, rate_max, accel_max)
    with localcontext() as context:
        context.prec = 80
        times = profile["times"]
        duration = sum(times)
        remaining = Decimal(Fraction(elapsed).numerator) / Decimal(Fraction(elapsed).denominator)
        value, velocity = profile["start"], profile["rate"]
        reference = (profile["target"], Decimal(0), Decimal(0))
        if remaining < duration:
            for accel, time in zip((profile["accel"], Decimal(0), -profile["accel"]), times):
                used = min(time, remaining)
                final_rate = velocity + accel*used
                value += (velocity+final_rate)*used/2
                if remaining < time:
                    reference = (value, final_rate, accel)
                    break
                remaining -= time
                velocity = final_rate
        # u=2^-24; gamma_n=n*u/(1-n*u). Operation-count budgets cover
        # residual rounding, sqrt/division, phase propagation and query sums.
        u = Decimal(2)**-24
        gamma = lambda n: n*u/(1-n*u)
        tol_time = gamma(16)*duration
        tol_rate = gamma(32)*(abs(profile["rate"])+abs(profile["accel"])*duration+profile["peak"])
        tol_value = gamma(64)*(abs(profile["start"])+abs(profile["target"])
                              + abs(profile["rate"])*duration+abs(profile["accel"])*duration**2/2)
        return list(map(float, (*reference, *times, tol_value, tol_rate, tol_time)))


def prescribed_trapezoid(start, start_rate, accel, durations, elapsed, dtype=F64):
    """Integrate prescribed phases by rate-area; do not solve planning timings."""
    value, rate, remaining = map(dtype, (start, start_rate, elapsed))
    for acceleration, duration in zip((accel, 0, -accel), durations):
        a, duration = map(dtype, (acceleration, duration))
        used = min(remaining, duration)
        end_rate = dtype(rate + dtype(a * used))
        value = dtype(value + dtype(dtype(dtype(rate + end_rate) * used) / dtype(2)))
        if remaining < duration:
            return [float(value), float(end_rate), float(a)]
        rate = end_rate
        remaining = dtype(remaining - duration)
    return [float(value), float(rate), 0.0]


def kinematic_math(operation, first, second, third, dtype=F64):
    """Scalar constant-rate/acceleration relations from the planning contract."""
    a, b, c = map(dtype, (first, second, third))
    if operation == 0:  # Constant-rate span.
        return dtype(a * b)
    if operation == 1:  # Span from rate, acceleration and elapsed time.
        return dtype(dtype(a * c) + dtype(dtype(dtype(0.5) * b) * dtype(c * c)))
    if operation == 2:  # Span from a rate change and acceleration.
        return dtype(dtype(dtype(b * b) - dtype(a * a)) / dtype(dtype(2) * c))
    if operation == 3:  # Rate at elapsed time.
        return dtype(a + dtype(b * c))
    if operation == 4:  # Duration at a constant rate.
        return dtype(a / b)
    if operation == 5:  # Duration for a rate change.
        return dtype(dtype(b - a) / c)
    raise ValueError("Unknown kinematic formula")


def is_finite(x):
    """非有限判定：NaN 自不相等；上下界取 float 最大值（与 C++ is_finite 同语义）。"""
    return (x == x) and (x <= FLOAT_MAX) and (x >= -FLOAT_MAX)


def clamp(val, interval):
    """Signed interval; disabled ranges preserve the finite value."""
    enabled, lower, upper = interval
    return min(upper, max(lower, val)) if enabled else val


class LPF:
    """一阶低通：alpha = dt/(Tf+dt)；Tf=0 → 直通。无 dt 守卫（调用方保证 dt>0）。"""

    def __init__(self, Tf, dtype=F64):
        self.dtype = dtype
        self.Tf = dtype(Tf)
        self.prev = dtype(0.0)

    def reset(self):
        self.prev = self.dtype(0.0)

    def set_state(self, x):
        self.prev = self.dtype(x)

    def calc(self, raw, dt):
        d = self.dtype
        raw = d(raw)
        dt = d(dt)
        alpha = d(dt / d(self.Tf + dt))
        self.prev = d(d(alpha * raw) + d(d(d(1.0) - alpha) * self.prev))
        return self.prev


class Ramp:
    """斜率限制器：每帧 clamp 到 [prev ± max_rate·dt]；max_rate=0 → 冻结输出。"""

    def __init__(self, max_rate, dtype=F64):
        self.dtype = dtype
        self.max_rate = dtype(max_rate)
        self.prev = dtype(0.0)

    def reset(self):
        self.prev = self.dtype(0.0)

    def set_state(self, x):
        self.prev = self.dtype(x)

    def calc(self, cmd, dt):
        d = self.dtype
        cmd = d(cmd)
        dt = d(dt)
        step = d(self.max_rate * dt)
        out = cmd
        if cmd > d(self.prev + step):
            out = d(self.prev + step)
        elif cmd < d(self.prev - step):
            out = d(self.prev - step)
        self.prev = out
        return out


class PID:
    """PID reference from the contract; numerical candidates commit atomically."""

    def __init__(self, kp, ki, kd, out_range=None, i_range=None, thresh_i_sep=0.0,
                 max_rate_out=0.0, d_filter_Tf=0.0, dtype=F64,
                 conditional_integration=False, thresh_i_resume=0.0, i_sep_hysteresis=False, back_calculation_Tt=0.0):
        self.dtype = dtype
        for name, value in zip(
                ("kp", "ki", "kd", "thresh_i_sep", "max_rate_out", "thresh_i_resume", "back_calculation_Tt"),
                (kp, ki, kd, thresh_i_sep, max_rate_out, thresh_i_resume, back_calculation_Tt)):
            setattr(self, name, dtype(value))
        def interval(value):
            enabled, lower, upper = value if value is not None else (False, 0, 0)
            return bool(enabled), dtype(lower), dtype(upper)
        self.out_range, self.i_range = interval(out_range), interval(i_range)
        self.conditional_integration = bool(conditional_integration)
        self.i_sep_hysteresis = bool(i_sep_hysteresis)
        self.d_filter = LPF(d_filter_Tf, dtype)
        self.ramp_out = Ramp(max_rate_out, dtype)
        self.reset()

    def config_valid(self):
        ranges_valid = all(is_finite(low) and is_finite(high)
                           and (not enabled or low <= 0 <= high)
                           for enabled, low, high in (self.out_range, self.i_range))
        return ranges_valid and all(is_finite(v) for v in (
            self.kp, self.ki, self.kd, self.thresh_i_sep,
            self.max_rate_out, self.d_filter.Tf, self.thresh_i_resume, self.back_calculation_Tt)) and self.d_filter.Tf >= 0 \
            and self.back_calculation_Tt >= 0 and self.thresh_i_resume >= 0 and (not self.i_sep_hysteresis or self.thresh_i_resume < self.thresh_i_sep)

    def reset(self):
        d = self.dtype
        self.integral = self.error_prev = self.measure_prev = self.last_output = d(0)
        self.error = self.p_term = self.d_term = self.ff_term = self.i_term = d(0)
        self.d_filter.reset()
        self.ramp_out.reset()
        self.out_saturated = self.i_saturated = self.i_frozen = False
        self.dt_rejected = self.i_blocked = False
        self.integral_frozen = False
        self.tracking = False
        self.input_fault = not self.config_valid()

    def set_gains(self, kp, ki, kd):
        gains = tuple(map(self.dtype, (kp, ki, kd)))
        if not all(is_finite(v) for v in gains):
            self.input_fault = True
            return
        self.kp, self.ki, self.kd = gains

    def set_integral(self, value):
        value = self.dtype(value)
        if not self.config_valid() or not is_finite(value):
            self.input_fault = True
            return
        self.integral = self.dtype(clamp(value, self.i_range))

    def initialize(self, error_prev=0.0, measure_prev=0.0, integral=0.0,
                   d_filter_output=0.0, output=0.0):
        d = self.dtype
        error, measure, i, filtered, out = map(
            d, (error_prev, measure_prev, integral, d_filter_output, output))
        with np.errstate(over="ignore", invalid="ignore"):
            proportional = d(self.kp * error)
        valid = self.config_valid() and all(is_finite(value) for value in
                    (error, measure, i, filtered, out, proportional))
        if not valid or clamp(i, self.i_range) != i or clamp(out, self.out_range) != out:
            self.input_fault = True
            return False
        self.error_prev, self.measure_prev = error, measure
        self.integral, self.last_output = i, out
        self.i_term = i
        self.d_filter.set_state(filtered)
        self.ramp_out.set_state(out)
        self.error, self.p_term, self.d_term = error, proportional, filtered
        self.ff_term = d(0)
        self.out_saturated = self.i_saturated = self.i_frozen = False
        self.dt_rejected = self.i_blocked = False
        self.integral_frozen = False
        self.tracking = False
        return True

    @staticmethod
    def _require_finite(*values):
        if not all(is_finite(v) for v in values):
            raise FloatingPointError("non-finite PID candidate")

    def calc(self, cmd, measure, dt, measure_dot=None, limit_pos=False, limit_neg=False,
             feedforward=0.0, tracking=False, tracking_output=0.0):
        # Faults are explicit; a failed candidate never changes numerical history.
        try:
            with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
                return self._calculate(cmd, measure, dt, measure_dot, limit_pos, limit_neg, feedforward, tracking, tracking_output)
        except FloatingPointError:
            self.input_fault = True
            return self.last_output

    def _calculate(self, cmd, measure, dt, measure_dot, limit_pos, limit_neg, feedforward, tracking, tracking_output):
        d = self.dtype
        cmd, measure, dt = map(d, (cmd, measure, dt))
        if not self.config_valid():
            raise FloatingPointError("invalid PID configuration")
        self._require_finite(cmd, measure, dt)
        feedforward = d(feedforward)
        self._require_finite(feedforward)
        if measure_dot is not None:
            measure_dot = d(measure_dot)
            self._require_finite(measure_dot)
        tracking_output = d(tracking_output)
        if tracking:
            self._require_finite(tracking_output)
        rejected = bool(dt < d(1e-9) or dt > d(0.5))
        if rejected:
            dt = d(0.001)

        error = d(cmd - measure)
        p_term = d(self.kp * error)
        self._require_finite(error, p_term)
        if measure_dot is None:
            difference = d(measure - self.measure_prev)
            factor = d(d(-self.kd) * d(d(1) / dt))
            self._require_finite(difference, factor)
            raw_d = d(factor * difference)
        else:
            raw_d = d(d(-self.kd) * measure_dot)
        self._require_finite(raw_d)
        alpha = d(dt / d(self.d_filter.Tf + dt))
        filtered = d(d(alpha * raw_d) + d(d(d(1) - alpha) * self.d_filter.prev))
        pd = d(p_term + filtered)
        self._require_finite(filtered, pd)
        contribution = pd if feedforward == 0 else d(pd + feedforward)
        self._require_finite(contribution)

        frozen = blocked = saturated_output = saturated_integral = False
        if tracking:
            integral = d(tracking_output - contribution)
            self._require_finite(integral)
            if clamp(tracking_output, self.out_range) != tracking_output or clamp(integral, self.i_range) != integral:
                raise FloatingPointError("tracking output unreachable")
            output = tracking_output
            integral_next = integral
        else:
            error_sum = d(error + self.error_prev)
            increment = d(d(d(self.ki * dt) * d(0.5)) * error_sum)
            candidate = d(self.integral + increment)
            self._require_finite(error_sum, increment, candidate)
            threshold = self.thresh_i_resume if self.i_sep_hysteresis and self.integral_frozen else self.thresh_i_sep
            frozen = bool(self.thresh_i_sep > 0 and abs(error) > threshold)
            blocked = False
            if not frozen and self.conditional_integration:
                base = d(contribution + self.integral)
                self._require_finite(base)
                positive, negative = bool(limit_pos), bool(limit_neg)
                enabled, lower, upper = self.out_range
                if enabled:
                    positive |= bool(base >= upper)
                    negative |= bool(base <= lower)
                blocked = bool((positive and increment > 0) or (negative and increment < 0))
            integral = self.integral if frozen or blocked else d(clamp(candidate, self.i_range))
            request = d(contribution + integral)
            self._require_finite(request)
            limited = d(clamp(request, self.out_range))
            output = limited
            if self.max_rate_out > 0:
                step = d(self.max_rate_out * dt)
                low, high = d(self.last_output - step), d(self.last_output + step)
                self._require_finite(step, low, high)
                output = high if limited > high else low if limited < low else limited
            self._require_finite(output)

            saturated_output = bool(limited != request)
            saturated_integral = bool(not frozen and not blocked and integral != candidate)
            integral_next = integral
            if self.back_calculation_Tt > 0 and output != request:
                difference = d(output - request)
                denominator = d(self.back_calculation_Tt + dt)
                alpha_feedback = d(dt / denominator)
                correction = d(alpha_feedback * difference)
                candidate_feedback = d(integral + correction)
                self._require_finite(difference, denominator, alpha_feedback, correction, candidate_feedback)
                integral_next = d(clamp(candidate_feedback, self.i_range))
        self.i_term = integral
        self.error, self.p_term, self.d_term = error, p_term, filtered
        self.ff_term = feedforward
        self.integral, self.last_output = integral_next, output
        self.error_prev, self.measure_prev = error, measure
        self.d_filter.prev, self.ramp_out.prev = filtered, output
        self.out_saturated = saturated_output
        self.i_saturated = saturated_integral
        self.i_frozen, self.dt_rejected, self.i_blocked = frozen, rejected, blocked
        if not tracking:
            self.integral_frozen = frozen
        self.tracking = bool(tracking)
        return output

class SmoothPlanner:
    """二阶轨迹规划：Ramp（梯形限速）+ 两级 LPF（S 曲线圆角）。"""

    def __init__(self, max_rate, Tf, dtype=F64):
        self.dtype = dtype
        self.ramp = Ramp(max_rate, dtype)
        self.f1 = LPF(Tf, dtype)
        self.f2 = LPF(Tf, dtype)

    def reset(self):
        self.ramp.reset()
        self.f1.reset()
        self.f2.reset()

    def set_state(self, x):
        self.ramp.set_state(x)
        self.f1.set_state(x)
        self.f2.set_state(x)

    def calc(self, cmd, dt):
        ramped = self.ramp.calc(cmd, dt)
        return self.f2.calc(self.f1.calc(ramped, dt), dt)


class Deadzone:
    """抛物线软死区：|e| < range → e·(|e|/range)；区外原样；range<=0 → 直通。无状态。"""

    def __init__(self, range=0.0, soft=True, dtype=F64):
        self.dtype = dtype
        self.range = dtype(range)
        self.soft = bool(soft)

    def calc(self, error):
        d = self.dtype
        error = d(error)
        abs_error = d(abs(error))
        if abs_error < self.range:
            if self.soft:
                return d(error * d(abs_error / self.range))
            return d(0.0)
        return error
