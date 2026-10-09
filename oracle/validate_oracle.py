#!/usr/bin/env python3
"""validate_oracle.py —— 给 oracle 自己找尺子（本文件不产出黄金向量）。

为什么要有它：oracle 是"唯一可信"，但谁来证明 oracle 可信？
用【外借的独立实现】和【精确算术】交叉验证（各自的语义差异在下面逐条写明）：

  ① scipy.signal.lfilter —— LPF：同一差分方程的教科书实现，应逐样本一致（~1e-15）；
  ② scipy.signal.lfilter —— PID 线性部分（无限幅/无分离/无斜坡时）：
       I 通道（梯形）= ki·dt/2·(1+z⁻¹)/(1-z⁻¹)
       D 通道（对测量微分）= -kd/dt·(1-z⁻¹)
       P 通道 = kp
     三通道叠加，与 oracle 逐样本比对；
  ③ fractions.Fraction —— 精确有理数重算（含钳位、分离、斜坡等全部非线性路径）：
     这是对"算术本身"的真值，不依赖任何浮点实现；
  ④ 解析式 —— LPF 阶跃闭式解 y[k] = 1-(1-α)^k、Ramp 分段线性。

用法：python3 oracle/validate_oracle.py     （退出码 0 = 全部通过）
"""

import sys
from fractions import Fraction as Fr

import numpy as np
from scipy import signal

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from refctl import F64, LPF, PID, Ramp, SmoothPlanner, Deadzone, clamp  # noqa: E402

FAIL = 0


def legacy_pid(kp, ki, kd, limit_out, limit_i, *args, **kwargs):
    """Migrate historical fixtures only; not part of the oracle runtime."""
    def interval(magnitude):
        return (False, 0, 0) if np.isfinite(magnitude) and magnitude <= 0 else (True, -magnitude, magnitude)
    return PID(kp, ki, kd, interval(limit_out), interval(limit_i), *args, **kwargs)


def check(name, cond, detail=""):
    global FAIL
    if cond:
        print(f"  ✅ {name}" + (f" —— {detail}" if detail else ""))
    else:
        FAIL += 1
        print(f"  ❌ {name} —— {detail}")


# ───────────────────────── ① / ④ LPF ─────────────────────────

def validate_lpf():
    print("\n① LPF vs scipy.signal.lfilter")
    dt, Tf = 0.001, 0.01
    x = [float(v) for v in np.sin(np.linspace(0, 20, 400)) * 3.0]
    alpha = dt / (Tf + dt)

    ref = signal.lfilter([alpha], [1.0, -(1.0 - alpha)], x)

    lpf = LPF(Tf)
    got = np.array([lpf.calc(xi, dt) for xi in x])
    err = float(np.max(np.abs(got - ref)))
    check("lfilter 逐样本一致", err < 1e-12, f"max|Δ| = {err:.3e}")

    print("\n④ LPF 阶跃闭式解 y[k] = 1-(1-α)^k")
    lpf = LPF(Tf)
    step_err = 0.0
    for k in range(1, 200):
        got = float(lpf.calc(1.0, dt))
        want = 1.0 - (1.0 - alpha) ** k
        step_err = max(step_err, abs(got - want))
    check("闭式解一致", step_err < 1e-12, f"max|Δ| = {step_err:.3e}")

    lpf = LPF(0.0)
    check("Tf=0 直通", abs(float(lpf.calc(1.234, dt)) - 1.234) == 0.0)


# ───────────────────────── ② PID 线性部分 ─────────────────────────

def validate_pid_linear():
    print("\n② PID 线性部分 vs scipy.signal.lfilter（无限幅/无分离/无斜坡/无 D 滤波）")
    dt = 0.001
    kp, ki, kd = 4.0, 200.0, 0.5
    n = 200
    cmd = np.ones(n)
    measure = 1.0 - np.exp(-np.linspace(0, 30, n))  # 任意确定性测量轨迹
    error = cmd - measure

    # P + I（梯形）合并：y[k]-y[k-1] = kp(e[k]-e[k-1]) + ki·dt/2·(e[k]+e[k-1])
    b = [kp + ki * dt / 2.0, -kp + ki * dt / 2.0]
    a = [1.0, -1.0]
    y_pi = signal.lfilter(b, a, error)

    # D（微分先行 + 无滤波）：y_d[k] = -kd/dt·(m[k]-m[k-1])
    y_d = signal.lfilter([-kd / dt, kd / dt], [1.0], measure)

    ref = y_pi + y_d

    pid = legacy_pid(kp, ki, kd, limit_out=1e9, limit_i=1e9)
    got = np.array([pid.calc(c, m, dt) for c, m in zip(cmd, measure)])
    err = float(np.max(np.abs(got - ref)))
    check("三通道叠加逐样本一致", err < 1e-10, f"max|Δ| = {err:.3e}")


# ───────────────────────── ③ 精确有理数 ─────────────────────────

def _exact_step(pid_cfg, rows):
    """精确有理数版 PID（逐字照 spec，与 refctl.PID 独立编写）。"""
    kp, ki, kd, lo, li, sep, mrate, dtf = (Fr(str(v)) for v in pid_cfg)
    integral = Fr(0)
    e_prev, m_prev = Fr(0), Fr(0)
    f_prev = Fr(0)
    r_prev = Fr(0)
    out_row = []
    for cmd, meas, dt in rows:
        cmd, meas, dt = Fr(str(cmd)), Fr(str(meas)), Fr(str(dt))
        if dt <= 0 or dt > Fr(1, 2):
            dt = Fr(1, 1000)
        error = cmd - meas
        p = kp * error
        i_t = integral + ki * dt * Fr(1, 2) * (error + e_prev)
        i_t = min(max(i_t, -li), li)
        if sep <= 0 or abs(error) <= sep:
            integral = i_t
        d_raw = -(kd) * (Fr(1) / dt) * (meas - m_prev)
        alpha = dt / (dtf + dt)
        f_prev = alpha * d_raw + (1 - alpha) * f_prev
        e_prev, m_prev = error, meas
        out = min(max(p + f_prev + integral, -lo), lo)
        if mrate > 0:
            step = mrate * dt
            out = min(max(out, r_prev - step), r_prev + step)
            r_prev = out
        out_row.append(out)
    return out_row


def validate_exact():
    print("\n③ PID（含钳位/分离/斜坡/D 滤波）vs 精确有理数")

    cases = [
        # (配置 kp,ki,kd,limit_out,limit_i,sep,max_rate,dTf, 输入行)
        ((4, 200, 0, 12, 12, 0, 0, 0), [(1, 0, 0.001), (1, 0.3, 0.001), (1, 0.9, 0.001)] * 4),
        ((20, 2000, 0, 1, 1, 0, 0, 0), [(1, 0, 0.001)] * 10 + [(1, 1.05, 0.001)] * 5),
        ((2, 100, 0.5, 50, 20, 0.5, 5, 0.005),
         [(1, 0, 0.001), (1, 0.6, 0.001), (1, 1.4, 0.001), (1, 0.2, 0.001)] * 3),
    ]
    for idx, (cfg, rows) in enumerate(cases):
        exact = _exact_step(cfg, rows)
        pid = legacy_pid(*cfg)
        got = [pid.calc(c, m, dt) for c, m, dt in rows]
        scale = max(1.0, max(abs(float(v)) for v in exact))
        err = max(abs(float(a) - float(b)) for a, b in zip(got, exact)) / scale
        check(f"case {idx} 相对误差", err < 1e-12, f"rel = {err:.3e}")

    print("\n③+ Ramp / SmoothPlanner vs 精确有理数（逐段性质）")
    r = Ramp(10.0)
    bound_ok, mono_ok, prev = True, True, 0.0
    cmd_seq = [100.0, 100.0, 100.0, -100.0, -100.0, 0.0, 0.0]
    for c in cmd_seq:
        out = float(r.calc(c, 0.1))
        if abs(out - prev) > 10.0 * 0.1 + 1e-12:
            bound_ok = False
        if prev > 0 and out < prev and c > 0:
            mono_ok = False
        prev = out
    check("Ramp 速率上界", bound_ok, "|Δ| ≤ max_rate·dt 全部成立")
    check("Ramp 单调趋向目标", mono_ok)
    frozen = Ramp(0.0)
    check("Ramp max_rate=0 冻结", float(frozen.calc(5.0, 0.1)) == 0.0)

    exact_rows = [(1.0, 0.001)] * 6
    sp = SmoothPlanner(100.0, 0.001)
    # 精确有理数：Ramp 首步 0.1 → f1: α=0.001/(0.001+0.001)=1/2 → 0.05 → f2: 0.025
    check("SmoothPlanner 首步 = Ramp+两级 LPF 组合",
          abs(float(sp.calc(1.0, 0.001)) - 0.025) < 1e-12, "0.1 → 0.05 → 0.025")


def validate_deadzone():
    print("\n③+ Deadzone vs 精确有理数 + 解析性质")
    dz = Deadzone(0.5, True)
    want = float(Fr(3, 10) * (Fr(3, 10) / Fr(5, 10)))          # 0.3·(0.3/0.5) = 0.18
    got = float(dz.calc(0.3))
    check("软衰减 e=0.3, range=0.5 → 0.18", abs(got - want) < 1e-12, f"{got:.17g}")

    check("边界 |e|=range 连续", float(dz.calc(0.5)) == 0.5)
    check("区外原样", float(dz.calc(1.2)) == 1.2 and float(dz.calc(-1.2)) == -1.2)
    check("同号不过零", all(float(Deadzone(0.5, True).calc(e)) * e >= 0 for e in
                          (-1.2, -0.3, -0.05, 0.0, 0.05, 0.3, 1.2)))

    hard = Deadzone(0.5, False)
    check("硬死区带内归零", float(hard.calc(0.3)) == 0.0 and float(hard.calc(-0.1)) == 0.0)
    check("硬死区带外原样", float(hard.calc(0.5)) == 0.5)

    off = Deadzone(0.0, True)
    check("range=0 直通（无除零）", all(float(off.calc(e)) == e for e in (-1.0, -0.2, 0.0, 0.2, 1.0)))

    # 单调：|e| 增大 → |out| 不减（在带内逐点验证）
    mono = True
    prev = 0.0
    for k in range(1, 60):
        out = abs(float(Deadzone(0.5, True).calc(k * 0.01)))
        if out < prev - 1e-15:
            mono = False
        prev = out
    check("软模式单调不降", mono)


def validate_nan_guard():
    print("\n③++ PID 非法输入守卫（M0 · C1，与 C++ 侧同语义）")
    pid = legacy_pid(0.0, 1000.0, 0.0, 1000.0, 1000.0)      # 输出 = 积分项
    base = float(pid.calc(1.0, 0.0, 0.001))           # 0.5
    nan = float("nan")
    inf = float("inf")
    hold = [float(pid.calc(nan, 0.0, 0.001)),
            float(pid.calc(1.0, nan, 0.001)),
            float(pid.calc(1.0, 0.0, nan)),
            float(pid.calc(inf, 0.0, 0.001))]
    resumed = float(pid.calc(1.0, 0.0, 0.001))        # 状态没被污染 → 0.5+1.0
    check("非法输入回退上一拍输出", all(abs(v - base) < 1e-15 for v in hold), f"{hold}")
    check("状态零污染（恢复后继续累积）", abs(resumed - 1.5) < 1e-15, f"{resumed}")


def validate_zero_semantics():
    print("\n③+++ 0 语义统一（roadmap D-1）")
    # 限幅类：0 = 不限幅（不再“钳死到 0”，默认配置输出不再恒 0）
    pid = legacy_pid(4.0, 200.0, 0.0, 0.0, 0.0)
    out = 0.0
    for _ in range(20):
        out = float(pid.calc(1.0, 0.0, 0.001))
    check("limit=0 → 不限幅（积分自由累积）", abs(out - 7.9) < 1e-9, f"{out:.6f}")

    # 输出限幅仍生效（> 0 时），而 limit_i=0 时积分不被限
    pid2 = legacy_pid(0.0, 500.0, 0.0, 1.0, 0.0)
    out2 = 0.0
    for _ in range(10):
        out2 = float(pid2.calc(1.0, 0.0, 0.001))
    check("limit_out>0 → 仍限幅；limit_i=0 → 不限积分", abs(out2 - 1.0) < 1e-12, f"{out2:.6f}")

    # 斜坡：Ramp 原语 0 = 冻结（不变）；PID 层 0 = 关闭 → 直通（构造期归一化，不串层）
    check("Ramp(0) 仍冻结（原语语义不变）", float(Ramp(0.0).calc(5.0, 0.01)) == 0.0)
    pid3 = legacy_pid(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)      # max_rate_out = 0
    check("PID max_rate_out=0 → 直通（不冻结）", abs(float(pid3.calc(5.0, 0.0, 0.01)) - 5.0) < 1e-15)


def validate_conditional_integration():
    """Exact arithmetic from the contract, independent of the float oracle."""
    from gen_golden import build_cases, run_pid_conditional, reference_snapshot_pairs, snapshot_cases
    from refctl import F32

    print("\n③++++ 条件积分/初始化完整状态 vs Fraction（可精确表示的固定输入）")

    def bound(value, config, prefix):
        if not config.get(prefix + "_enabled", 0):
            return value
        lower, upper = (Fr(str(config[prefix + suffix])) for suffix in ("_lower", "_upper"))
        return min(upper, max(lower, value))

    for case in build_cases():
        if case["component"] not in ("pid_conditional", "pid_initialized", "pid_feedforward", "pid_tracking"):
            continue
        config = case["params"]
        p = {name: Fr(str(config.get(name, 0))) for name in
             ("kp", "ki", "kd", "limit_out", "limit_i", "thresh_i_sep",
              "max_rate_out", "d_filter_Tf")}
        integral = previous_error = previous_measure = filtered_d = ramp = Fr(0)
        separation_frozen = False
        if "initial_output" in config:
            previous_error, previous_measure, integral, filtered_d, ramp = (
                Fr(str(config["initial_" + name])) for name in
                ("error_prev", "measure_prev", "integral", "d_filter_output", "output"))
        history_frozen = False
        exact = []
        initial_values = [previous_error, p["kp"]*previous_error, filtered_d, integral, ramp, Fr(0)]
        images = [[integral, previous_error, previous_measure, filtered_d, ramp, False]
                  + initial_values + [False]*7]
        for row in case["rows"]:
            cmd, measure, period, derivative = map(lambda value: Fr(str(value)), row[:4])
            rejected = period < Fr(1, 10**9) or period > Fr(1, 2)
            period = Fr(1, 1000) if rejected else period
            error = cmd - measure
            ff = Fr(str(row[7])) if case["component"] in ("pid_feedforward", "pid_tracking") else Fr(0)
            proportional = p["kp"] * error
            raw_derivative = -p["kd"] * (derivative if row[4] else
                                         (measure - previous_measure) / period)
            alpha = period / (p["d_filter_Tf"] + period)
            filtered_d = alpha * raw_derivative + (1 - alpha) * filtered_d
            tracking = case["component"] == "pid_tracking" and bool(row[8])
            if tracking:
                output = Fr(str(row[9]))
                integral = output - proportional - filtered_d - ff
                frozen = blocked = clipped_i = clipped_output = False
            else:
                increment = p["ki"] * period * (error + previous_error) / 2
                raw_integral = integral + increment
                if config.get("i_sep_hysteresis", False):
                    if separation_frozen:
                        separation_frozen = abs(error) > Fr(str(config["thresh_i_resume"]))
                    else:
                        separation_frozen = abs(error) > p["thresh_i_sep"]
                    frozen = separation_frozen
                else:
                    frozen = p["thresh_i_sep"] > 0 and abs(error) > p["thresh_i_sep"]
                blocked = False
                if config["conditional_integration"] and not frozen:
                    request = proportional + filtered_d + ff + integral
                    directions = [bool(row[5]), bool(row[6])]
                    if config["out_enabled"]:
                        directions[0] |= request >= Fr(str(config["out_upper"]))
                        directions[1] |= request <= Fr(str(config["out_lower"]))
                    blocked = (increment > 0 and directions[0]) or (increment < 0 and directions[1])
                clipped_i = False
                if not frozen and not blocked:
                    integral = bound(raw_integral, config, "i")
                    clipped_i = integral != raw_integral
                request = proportional + filtered_d + ff + integral
                output = bound(request, config, "out")
                clipped_output = output != request
                if p["max_rate_out"] > 0:
                    step = p["max_rate_out"] * period
                    output = min(ramp + step, max(ramp - step, output))
            ramp = output
            previous_error, previous_measure = error, measure
            values = [output, error, proportional, integral, filtered_d]
            if case["component"] in ("pid_feedforward", "pid_tracking"):
                values.append(ff)
            exact.append(values + [clipped_output, clipped_i, frozen, rejected, blocked]
                         + ([tracking] if case["component"] == "pid_tracking" else []))
            if not tracking and config.get("back_calculation_Tt", 0) > 0:
                weight = period / (Fr(str(config["back_calculation_Tt"])) + period)
                integral = bound(integral + weight*(output - request), config, "i")
            if not tracking:
                history_frozen = frozen
            images.append([integral, previous_error, previous_measure, filtered_d, output, history_frozen,
                           error, proportional, filtered_d, values[3], output, ff,
                           clipped_output, clipped_i, frozen, rejected, blocked, tracking, False])


        expected = [[float(value) for value in row] for row in exact]
        numeric = 6 if case["component"] in ("pid_feedforward", "pid_tracking") else 5
        check(f"{case['name']} exact representation",
              all(Fr.from_float(float(value)) == value for row in exact for value in row[:numeric]))
        # Exact equality is warranted here: every tested state value is dyadic
        # and exactly representable in both formats, including all filter steps.
        for dtype in (F64, F32):
            actual = run_pid_conditional(case, dtype)
            check(f"{case['name']} {dtype.__name__}", actual == expected)

        if case["name"] in {entry["name"] for entry in snapshot_cases()}:
            for dtype in (F64, F32):
                pairs = reference_snapshot_pairs(case, dtype)
                check(f"{case['name']} snapshot images Fraction {dtype.__name__}",
                      all([Fr.from_float(value) for value in pair[:19]] == images[index]
                          and [Fr.from_float(value) for value in pair[29:]] == images[index+1]
                          for index, pair in enumerate(pairs)))


def validate_initialization_lifecycle():
    from copy import deepcopy
    from refctl import F32

    print("\n③+++++ 初始化缓存、拒绝与故障生命周期")
    seed = dict(error_prev=0.25, measure_prev=0.5, integral=0.125,
                d_filter_output=0.125, output=0.5)

    def snapshot(pid):
        return (pid.error_prev, pid.measure_prev, pid.integral, pid.last_output,
                pid.d_filter.prev, pid.ramp_out.prev, pid.error, pid.p_term, pid.d_term,
                pid.out_saturated, pid.i_saturated, pid.i_frozen, pid.dt_rejected, pid.i_blocked, pid.ff_term)

    for dtype in (F64, F32):
        pid = legacy_pid(2.0, 4.0, 0.5, 1.0, 0.5, dtype=dtype)
        pid.calc(float("nan"), 0.0, 0.125)
        check(f"initialize {dtype.__name__} accepted", pid.initialize(**seed))
        expected_cache = tuple(map(float, (Fr(1, 4), Fr(1, 2), Fr(1, 8), Fr(1, 8), Fr(1, 2))))
        check(f"initialize {dtype.__name__} Fraction cache",
              tuple(map(float, (pid.error, pid.p_term, pid.integral, pid.d_term, pid.last_output)))
              == expected_cache)
        check(f"initialize {dtype.__name__} sticky fault", pid.input_fault)
        rejected = True
        for field in seed:
            for value in (float("nan"), float("inf"), -float("inf")):
                bad = {**seed, field: value}
                before = snapshot(pid)
                rejected &= not pid.initialize(**bad) and snapshot(pid) == before
        for field in ("integral", "output"):
            for value in (-2.0, 2.0):
                before = snapshot(pid)
                rejected &= not pid.initialize(**{**seed, field: value}) and snapshot(pid) == before
        check(f"initialize {dtype.__name__} rejects without partial writes", rejected)
        control = deepcopy(pid)
        check(f"initialize {dtype.__name__} continuation",
              pid.calc(1.0, 0.5, 0.125) == control.calc(1.0, 0.5, 0.125)
              and snapshot(pid) == snapshot(control))
        pid.reset()
        fresh = legacy_pid(2.0, 4.0, 0.5, 1.0, 0.5, dtype=dtype)
        check(f"initialize {dtype.__name__} reset", not pid.input_fault and snapshot(pid) == snapshot(fresh))


def validate_numeric_protection():
    """Independent bounds and state-identity properties, with no DUT dependency."""
    from copy import deepcopy
    from refctl import F32

    print("\n③++++++ 数值保护：IEEE 上界 / Fraction / 拒绝恒等性质")
    maximum = Fr((2**24 - 1) * 2**104)  # IEEE binary32: (2-2^-23)*2^127.
    check("binary32 upper bound", Fr.from_float(float(np.finfo(np.float32).max)) == maximum)
    check("overflow fixture proof", 2 * maximum > maximum and maximum / Fr(1, 8) > maximum)

    def snapshot(pid):
        return (pid.error_prev, pid.measure_prev, pid.integral, pid.last_output,
                pid.d_filter.prev, pid.ramp_out.prev, pid.error, pid.p_term, pid.d_term,
                pid.out_saturated, pid.i_saturated, pid.i_frozen, pid.dt_rejected, pid.i_blocked, pid.ff_term)

    def make(dtype, **values):
        return legacy_pid(**dict(dict(kp=0, ki=0, kd=0, limit_out=0, limit_i=0,
                               dtype=dtype), **values))

    for dtype in (F32, F64):
        invalid = (float("nan"), float("inf"), -float("inf"))
        for field in ("kp", "ki", "kd", "limit_out", "limit_i", "thresh_i_sep",
                      "max_rate_out", "d_filter_Tf"):
            valid = True
            for value in invalid:
                pid = make(dtype, **{field: value})
                before = snapshot(pid)
                valid &= pid.input_fault and pid.calc(1, 0, 0.125) == 0
                valid &= snapshot(pid) == before and not pid.initialize()
                pid.reset()
                valid &= pid.input_fault
            check(f"config {field} {dtype.__name__}", valid)
        pid = make(dtype, d_filter_Tf=-0.125)
        check(f"negative Tf {dtype.__name__}", pid.input_fault and not pid.initialize())

        valid = True
        pid = make(dtype, kp=1, ki=2, kd=0.5, max_rate_out=1, d_filter_Tf=0.125)
        pid.calc(1, 0.25, 0.125)
        before = snapshot(pid)
        for value in invalid:
            pid.set_integral(value)
            valid &= snapshot(pid) == before and pid.input_fault
            for field in range(3):
                gains = [4, 8, 2]
                gains[field] = value
                pid.set_gains(*gains)
                valid &= snapshot(pid) == before and (pid.kp, pid.ki, pid.kd) == (1, 2, 0.5)
        check(f"injection identity {dtype.__name__}", valid)

        # Only exact, binary-representable inputs; each fault follows a bound proof.
        m = float(maximum)
        cases = [
            (dict(kp=1), {}, (m, -m, 0.125), None),
            (dict(kp=m, limit_out=1), {}, (2, 0, 0.125), None),
            (dict(kd=m), {}, (0, 0, 0.125), None),
            (dict(kd=m), {}, (0, 0, 0.125), 2),
            ({}, dict(error_prev=m), (m, 0, 0.125), None),
            (dict(ki=m, limit_i=1), {}, (8, 0, 0.5), None),
            (dict(ki=4, limit_i=m), dict(integral=m), (m, 0, 0.5), None),
            (dict(ki=m, thresh_i_sep=1), {}, (8, 0, 0.5), None),
            (dict(kp=m, kd=m, limit_out=1), {}, (1, 0, 0.125), -1),
            (dict(kp=m, limit_out=1), dict(integral=m), (1, 0, 0.125), None),
            (dict(max_rate_out=m), dict(output=m), (0, 0, 0.5), None),
            (dict(max_rate_out=m), dict(output=-m), (0, 0, 0.5), None),
            (dict(ki=m, kd=0.5, d_filter_Tf=0.125), {}, (8, 0.25, 0.5), None),
        ]
        valid = True
        for cfg, seed, row, derivative in cases:
            pid = make(dtype, **cfg)
            valid &= pid.initialize(**seed)
            before = snapshot(pid)
            valid &= pid.calc(*row, measure_dot=derivative) == before[3]
            valid &= pid.input_fault and snapshot(pid) == before
            pid.reset()
            valid &= not pid.input_fault
        check(f"arithmetic rejection identity {dtype.__name__}", valid)

        pid = make(dtype, kp=1)
        check(f"disabled ramp extreme {dtype.__name__}", pid.calc(m, 0, 0.125) == m
              and not pid.input_fault)
        check(f"error sum fault {dtype.__name__}", pid.calc(m, 0, 0.125) == m
              and pid.input_fault)
        check(f"recovery {dtype.__name__}", pid.calc(0, 0, 0.125) == 0 and pid.input_fault)

        pid = make(dtype, kp=1, ki=2, kd=0.5, max_rate_out=1, d_filter_Tf=0.125)
        pid.calc(0.5, 0.25, 0.125)
        control = deepcopy(pid)
        pid.calc(float("nan"), 0, 0.125)
        check(f"hidden history continuation {dtype.__name__}",
              pid.calc(0.25, 0.125, 0.125) == control.calc(0.25, 0.125, 0.125)
              and snapshot(pid) == snapshot(control))

        pid = make(dtype, kp=1, ki=2, kd=0.25, max_rate_out=1, d_filter_Tf=0.125)
        pid.calc(0.5, 0.25, 0.125, feedforward=0.5)
        control = deepcopy(pid)
        before = snapshot(pid)
        for value in invalid:
            check(f"FF reject {dtype.__name__} {value}",
                  pid.calc(1, 0.5, 0.125, feedforward=value) == before[3]
                  and pid.input_fault and snapshot(pid) == before)
        check(f"FF recovery {dtype.__name__}",
              pid.calc(0.25, 0.125, 0.125, feedforward=-0.25)
              == control.calc(0.25, 0.125, 0.125, feedforward=-0.25)
              and snapshot(pid) == snapshot(control))
        check(f"FF initialize cache {dtype.__name__}",
              pid.initialize() and pid.ff_term == 0 and pid.input_fault)
        pid.reset()
        check(f"FF reset cache {dtype.__name__}", pid.ff_term == 0 and not pid.input_fault)

        pid = make(dtype, kp=m, limit_out=1)
        before = snapshot(pid)
        check(f"FF overflow before clamp {dtype.__name__}",
              pid.calc(1, 0, 0.125, feedforward=m) == before[3]
              and pid.input_fault and snapshot(pid) == before)


def validate_ranges():
    """Signed bounds and lifecycle properties, independent of the C++ implementation."""
    from copy import deepcopy
    from refctl import F32
    print("\n③++++++++ 区间限幅：Fraction / 拒绝恒等 / reset 性质")
    def snapshot(pid):
        return (pid.error_prev, pid.measure_prev, pid.integral, pid.last_output,
                pid.d_filter.prev, pid.ramp_out.prev, pid.error, pid.p_term, pid.d_term,
                pid.ff_term, pid.out_saturated, pid.i_saturated, pid.i_frozen,
                pid.dt_rejected, pid.i_blocked)
    for dtype in (F32, F64):
        rejected = True
        for output in (False, True):
            for enabled in (False, True):
                for index in (1, 2):
                    for value in (float("nan"), float("inf"), -float("inf")):
                        interval = [enabled, -1, 2]
                        interval[index] = value
                        pid = PID(1, 2, 0.25, dtype=dtype,
                                  **{"out_range" if output else "i_range": tuple(interval)})
                        before = snapshot(pid)
                        rejected &= pid.input_fault and pid.calc(1, 0, 0.125) == 0
                        rejected &= not pid.initialize() and snapshot(pid) == before
                        pid.set_integral(1)
                        rejected &= snapshot(pid) == before
                        pid.reset()
                        rejected &= pid.input_fault
            for low, high in ((2, -1), (1, 2), (-2, -1)):
                pid = PID(1, 2, 0, dtype=dtype,
                          **{"out_range" if output else "i_range": (True, low, high)})
                rejected &= pid.input_fault and not pid.initialize()
        check(f"ranges reject {dtype.__name__}", rejected)
        lifecycle = True
        for low, high in ((-0.5, 1), (0, 1), (-1, 0), (0, 0)):
            cfg = dict(out_range=(True, low, high), i_range=(True, low, high), dtype=dtype)
            pid = PID(1, 2, 0.25, **cfg)
            for value in (-4, 4):
                pid.set_integral(value)
                pid.calc(0, 0, 0.125)
                exact = min(Fr(str(high)), max(Fr(str(low)), Fr(value)))
                lifecycle &= Fr.from_float(float(pid.integral)) == exact
            for value in (low, high):
                pid.reset()
                lifecycle &= pid.initialize(integral=value, output=value)
                before = snapshot(pid)
                for field in ("integral", "output"):
                    for outside in (low - 1, high + 1):
                        lifecycle &= not pid.initialize(**{field: outside}) and snapshot(pid) == before
                pid.reset()
                fresh = PID(1, 2, 0.25, **cfg)
                lifecycle &= snapshot(pid) == snapshot(fresh) and not pid.input_fault
                control = deepcopy(pid)
                pid.calc(float("nan"), 0, 0.125)
                lifecycle &= pid.calc(0.5, 0.25, 0.125) == control.calc(0.5, 0.25, 0.125)
                lifecycle &= snapshot(pid) == snapshot(control)
        check(f"ranges lifecycle {dtype.__name__}", lifecycle)


def validate_kinematic_math():
    """Exact arithmetic validates fixed scalar fixtures independently."""
    from gen_golden import build_cases
    from refctl import F32, kinematic_math
    cases = [case for case in build_cases() if case["component"] == "kinematic_math"]
    check("kinematic math fixtures present", len(cases) == 1)
    for dtype in (F32, F64):
        exact = True
        for operation, first, second, third in cases[0]["rows"]:
            a, b, c = map(Fr, (first, second, third))
            if operation == 0:
                want = a * b
            elif operation == 1:
                want = a * c + b * c ** 2 / 2
            elif operation == 2:
                want = (b ** 2 - a ** 2) / (2 * c)
            elif operation == 3:
                want = a + b * c
            elif operation == 4:
                want = a / b
            else:
                want = (b - a) / c
            got = kinematic_math(operation, first, second, third, dtype)
            exact &= Fr.from_float(float(got)) == want
        check(f"kinematic math Fraction {dtype.__name__}", exact)


def validate_prescribed_trapezoid():
    """Borrow exact area integration, independently of phase sampling/planning."""
    from gen_golden import build_cases
    from refctl import F32, prescribed_trapezoid
    cases = [case for case in build_cases() if case["component"] == "trapezoid_core"]
    check("trapezoid analytic fixtures present", len(cases) == 10)
    for case in cases:
        p = case["params"]
        q, v = map(Fr, (p["start"], p["start_rate"]))
        phases = []
        for accel, name in zip((p["phase_accel"], 0, -p["phase_accel"]), ("t_accel", "t_cruise", "t_brake")):
            a, duration = Fr(accel), Fr(p[name])
            phases.append((q, v, a, duration))
            end_rate = v + a * duration
            check(case["name"] + " rate/accel bounds",
                  max(abs(v), abs(end_rate)) <= Fr(p["max_rate"]) and abs(a) <= Fr(p["max_accel"]))
            if name == "t_cruise" and duration > 0:
                check(case["name"] + " cruise reaches limit", abs(v) == Fr(p["max_rate"]))
            q += v * duration + a * duration ** 2 / 2
            v = end_rate
        check(case["name"] + " exact endpoint", q == Fr(p["target"]) and v == 0)
        for dtype in (F32, F64):
            exact = True
            for (elapsed,) in case["rows"]:
                remaining = Fr(elapsed)
                want = (q, v, Fr(0))
                for initial_value, initial_rate, a, duration in phases:
                    if remaining < duration:
                        want = (initial_value + initial_rate * remaining + a * remaining ** 2 / 2,
                                initial_rate + a * remaining, a)
                        break
                    remaining -= duration
                got = prescribed_trapezoid(p["start"], p["start_rate"], p["phase_accel"],
                                           [p[key] for key in ("t_accel", "t_cruise", "t_brake")], elapsed, dtype)
                exact &= tuple(Fr.from_float(value) for value in got) == want
            check(case["name"] + f" Fraction samples {dtype.__name__}", exact)


def validate_boundary_trapezoid():
    """Exact Fraction area/endpoint checks independently validate Decimal roots."""
    from gen_golden import build_cases
    from refctl import boundary_profile, boundary_trapezoid
    cases = [case for case in build_cases() if case["component"] == "trapezoid_boundary"]
    check("boundary fixtures present", len(cases) == 8)
    for case in cases:
        p = case["params"]
        model = boundary_profile(p["start"], p["target"], p["start_rate"], p["max_rate"], p["max_accel"])
        q, v = Fr(p["start"]), Fr(p["start_rate"])
        times = tuple(map(Fr, model["times"]))
        accel = Fr(model["accel"])
        phases = []
        for a, duration in zip((accel, Fr(0), -accel), times):
            phases.append((q, v, a, duration))
            q += v*duration + a*duration**2/2
            v += a*duration
        scale = max(Fr(1), abs(Fr(p["start"])), abs(Fr(p["target"])),
                    abs(Fr(p["start_rate"])), abs(accel), sum(times))
        # 80-digit Decimal: at most 64 operations, with up to cubic scale
        # amplification through root/time and area arithmetic.
        decimal_budget = 64 * scale**3 / Fr(10**79)
        check(case["name"] + " exact-area endpoint",
              abs(q-Fr(p["target"])) <= decimal_budget and abs(v) <= decimal_budget)
        check(case["name"] + " positive durations", all(t >= 0 for t in times))
        for (elapsed,) in case["rows"]:
            remaining = Fr(elapsed)
            want = (Fr(p["target"]), Fr(0), Fr(0))
            if remaining < sum(times):
                for initial, rate, a, duration in phases:
                    if remaining < duration:
                        want = (initial+rate*remaining+a*remaining**2/2, rate+a*remaining, a)
                        break
                    remaining -= duration
            got = boundary_trapezoid(p["start"], p["target"], p["start_rate"],
                                     p["max_rate"], p["max_accel"], elapsed)
            rounded_ok = all(abs(Fr(value)-expected) <= decimal_budget + abs(expected)/2**52
                             for value, expected in zip(got[:3], want))
            check(case["name"] + " Fraction sample", rounded_ok)
            if elapsed == 0:
                check(case["name"] + " exact initial", got[:2] == [p["start"], p["start_rate"]])


def main():
    print("oracle 自验（外借尺子：scipy.signal.lfilter / fractions.Fraction / 解析式）")
    validate_lpf()
    validate_pid_linear()
    validate_exact()
    validate_deadzone()
    validate_nan_guard()
    validate_zero_semantics()
    validate_conditional_integration()
    validate_initialization_lifecycle()
    validate_numeric_protection()
    validate_ranges()
    validate_kinematic_math()
    validate_prescribed_trapezoid()
    validate_boundary_trapezoid()
    print()
    if FAIL:
        print(f"❌ {FAIL} 项未通过 —— oracle 不可信，先修 oracle")
        return 1
    print("✅ oracle 全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
