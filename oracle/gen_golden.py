#!/usr/bin/env python3
"""gen_golden.py —— 用 oracle 生成 tests/golden/*.csv（提交进仓库，CI 无需 Python）。

容差怎么来（不许手拍，见 AGENTS.md §2）：
    dev   = max|oracle 在 float32 下的输出 − oracle 在 float64 下的输出|
            —— 同一算法、同一输入、同精度下的自身舍入上界（实测，不是估计）
    scale = max(1, max|float64 输出|)
    tol   = 8·dev + 1e-6·scale
            —— 8 = 安全系数（覆盖 C++ 侧算子顺序/常量折叠差异）；1e-6·scale = 绝对下限
文件头把 dev 与 tol 都写出来，C++ 测试读 tol 并打印实测偏差，便于审计。
条件积分与初始化的 dyadic 用例经 Fraction 验证为精确可表示且 dev=0，使用 tol=0。

用法：python3 oracle/gen_golden.py
"""

import hashlib
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

from refctl import F32, F64, LPF, PID, Ramp, SmoothPlanner, Deadzone, kinematic_math, prescribed_trapezoid, boundary_trapezoid  # noqa: E402

GOLDEN_DIR = os.path.join(ROOT, "tests", "golden")
SAFETY = 8.0
ABS_FLOOR = 1e-6


def const(v, n):
    return [v] * n


def ladder(vals, n):
    return [vals[k % len(vals)] for k in range(n)]


def pid_rows(cmd_seq, measure_seq, dt_seq):
    return [(c, m, d) for c, m, d in zip(cmd_seq, measure_seq, dt_seq)]


def sim_rows(seq, dt_seq):
    return [(v, d) for v, d in zip(seq, dt_seq)]


def build_cases():
    cases = []

    def add(name, component, params, rows):
        cases.append({"name": name, "component": component, "params": params, "rows": rows})

    # ── PID ──────────────────────────────────────────────
    n = 24
    add("pid_p_only", "pid",
        {"kp": 4.0, "ki": 0.0, "kd": 0.0, "limit_out": 100.0, "limit_i": 0.0},
        pid_rows(const(1.0, n), ladder([0.0, 0.2, 0.5, 0.8, 0.95, 1.0, 1.0, 0.9], n), const(0.001, n)))

    n = 32
    add("pid_step_integral", "pid",
        {"kp": 4.0, "ki": 200.0, "kd": 0.0, "limit_out": 1000.0, "limit_i": 1000.0},
        pid_rows(const(1.0, n), ladder([0.0, 0.0, 0.1, 0.25, 0.45, 0.65, 0.8, 0.9, 0.96, 1.0], n),
                 const(0.001, n)))

    n = 30
    add("pid_sat_limit", "pid",
        {"kp": 20.0, "ki": 2000.0, "kd": 0.0, "limit_out": 1.0, "limit_i": 1.0},
        pid_rows(const(1.0, n),
                 [0.0] * 15 + [0.2] * 5 + [0.8] * 5 + [1.2] * 5, const(0.001, n)))

    n = 24
    add("pid_integral_separation", "pid",
        {"kp": 4.0, "ki": 200.0, "kd": 0.0, "limit_out": 100.0, "limit_i": 100.0,
         "thresh_i_sep": 0.5},
        pid_rows(const(1.0, n),
                 [0.0] * 4 + [0.2] * 4 + [0.6] * 4 + [0.75] * 4 + [0.9] * 4 + [1.05] * 4,
                 const(0.001, n)))

    n = 30
    add("pid_d_lpf", "pid",
        {"kp": 2.0, "ki": 50.0, "kd": 0.5, "limit_out": 50.0, "limit_i": 20.0,
         "d_filter_Tf": 0.005},
        pid_rows(const(1.0, n),
                 ladder([0.0, 0.0, 0.5, 0.52, 0.51, 0.9, 0.92, 0.4, 0.38, 0.4], n),
                 const(0.001, n)))

    n = 16
    add("pid_dt_guard", "pid",
        {"kp": 2.0, "ki": 500.0, "kd": 0.1, "limit_out": 50.0, "limit_i": 50.0},
        pid_rows(const(1.0, n), const(0.3, n),
                 ladder([0.001, 0.0, -0.5, 2.0, 0.001, 0.6, 0.001, 0.0005], n)))

    # dt 系数缓存（热路径批 3）：dt 来回切换、同 dt 下中途改增益，滤波与反算同时启用。
    # 期望由本 oracle 逐拍现算（没有缓存），容差照常由 float32/float64 偏差推导。
    n = 32
    cache_params = {"kp": 2.0, "ki": 50.0, "kd": 0.05, "limit_out": 1.5, "limit_i": 1.0,
                    "d_filter_Tf": 0.004, "back_calculation_Tt": 0.02}
    cache_cmd = ladder([1.0, 1.0, 0.4, -0.6, -0.6, 2.0, 0.2, 0.0], n)
    cache_measure = ladder([0.0, 0.1, 0.35, 0.3, -0.2, 0.05, 0.6, 0.25, 0.1, -0.1], n)
    cache_dt = ladder([0.001, 0.001, 0.0005, 0.002, 0.002, 0.0013, 0.001, 0.0005], n)
    add("pid_cache_dt_switch", "pid", dict(cache_params), pid_rows(cache_cmd, cache_measure, cache_dt))
    add("pid_cache_retune", "pid",
        {**cache_params, "retune_step": 12, "retune_kp": 1.0, "retune_ki": 120.0, "retune_kd": 0.02},
        pid_rows(cache_cmd, cache_measure, const(0.001, n)))
    add("pid_cache_retune_dt_switch", "pid",
        {**cache_params, "retune_step": 13, "retune_kp": 3.0, "retune_ki": 20.0, "retune_kd": 0.08},
        pid_rows(cache_cmd, cache_measure, cache_dt))

    # 0 语义统一（roadmap D-1）：限幅类 limit = 0 → 不限幅
    n = 20
    add("pid_limit_unlimited", "pid",
        {"kp": 4.0, "ki": 200.0, "kd": 0.0, "limit_out": 0.0, "limit_i": 0.0},
        pid_rows(const(1.0, n), const(0.0, n), const(0.001, n)))

    n = 24
    add("pid_i_unlimited_out_limited", "pid",
        {"kp": 0.0, "ki": 500.0, "kd": 0.0, "limit_out": 1.0, "limit_i": 0.0},
        pid_rows(const(1.0, n), const(0.0, n), const(0.001, n)))

    # 观测出口（M1）：输出 + 两个本拍饱和标志（0/1），标志由 oracle 逐拍算；粘滞 input_fault 不在黄金向量（见 smoke）
    n = 12
    add("pid_flags_sat", "pid_flags",
        {"kp": 20.0, "ki": 2000.0, "kd": 0.0, "limit_out": 1.0, "limit_i": 0.5},
        pid_rows(const(1.0, n), const(0.0, n), const(0.001, n)))

    n = 12
    add("pid_flags_clean", "pid_flags",
        {"kp": 4.0, "ki": 200.0, "kd": 0.0, "limit_out": 100.0, "limit_i": 100.0},
        pid_rows(const(1.0, n), const(0.0, n), const(0.001, n)))

    # 外部微分注入（A1）：measure_dot 列直接替代环内差分（kd 生效，之后同样过 D 滤波）
    n = 12
    add("pid_ext_deriv", "pid_ports",
        {"kp": 0.0, "ki": 0.0, "kd": 0.1, "limit_out": 100.0, "limit_i": 100.0},
        [(0.0, 0.5, 0.001, md) for md in ladder([-50.0, 25.0, 0.0, 10.0], n)])

    # ── LPF ──────────────────────────────────────────────
    n = 24
    add("lpf_step", "lpf", {"Tf": 0.01},
        sim_rows([1.0] * 10 + [0.0] * 7 + [-1.0] * 7, const(0.001, n)))

    n = 16
    add("lpf_passthrough", "lpf", {"Tf": 0.0},
        sim_rows(ladder([0.5, 1.0, -0.25, 2.0, 0.0], n), const(0.002, n)))

    # ── Ramp ─────────────────────────────────────────────
    n = 20
    add("ramp_rate_limit", "ramp", {"max_rate": 10.0},
        sim_rows([100.0] * 6 + [-100.0] * 8 + [0.0] * 6, const(0.05, n)))

    n = 10
    add("ramp_frozen", "ramp", {"max_rate": 0.0},
        sim_rows(ladder([5.0, -3.0, 0.0], n), const(0.01, n)))

    # ── SmoothPlanner ────────────────────────────────────
    n = 24
    add("planner_step", "smooth_planner", {"max_rate": 5.0, "Tf": 0.01},
        sim_rows([1.0] * 12 + [0.0] * 12, const(0.001, n)))

    # ── Deadzone ─────────────────────────────────────────
    dz = ladder([-1.2, -0.5, -0.3, -0.1, 0.0, 0.1, 0.3, 0.5, 1.2], 15)
    add("deadzone_soft", "deadzone", {"range": 0.5, "soft": 1.0}, [(e,) for e in dz])
    add("deadzone_hard", "deadzone", {"range": 0.5, "soft": 0.0}, [(e,) for e in dz])
    add("deadzone_disabled", "deadzone", {"range": 0.0, "soft": 1.0},
        [(e,) for e in ladder([-1.0, -0.2, 0.0, 0.2, 1.0], 10)])

    # Conditional integration: fixed dyadic fixtures, independently checked with
    # Fraction in validate_oracle.py. No inputs are generated by a controller.
    def conditional(name, params, rows):
        config = {"conditional_integration": 1.0, **params}
        add(name, "pid_conditional", config, rows)

    def rows_for(commands, *, measure=0.0, dt=0.125):
        return [(cmd, measure, dt, 0.0, 0.0, 0.0, 0.0) for cmd in commands]

    conditional("pid_ci_cross_recover", {"ki": 2.0, "limit_out": 1.0},
                rows_for([1.0] * 7 + [-1.0] * 8))
    conditional("pid_ci_negative_ki", {"ki": -2.0, "limit_out": 1.0},
                rows_for([1.0] * 7 + [-0.25, -1.0, -1.0, 1.0, 1.0]))
    conditional("pid_ci_exact_boundary", {"ki": 4.0, "limit_out": 0.25},
                rows_for([1.0, 1.0, -0.25, -1.0, -1.0, -1.0, 1.0, 1.0]))
    conditional("pid_ci_negative_boundary", {"ki": 4.0, "limit_out": 0.25},
                rows_for([-1.0, -1.0, 0.25, 1.0, 1.0, 1.0, -1.0, -1.0]))
    conditional("pid_ci_current_pd", {"kp": 2.0, "ki": 4.0, "limit_out": 1.0},
                rows_for([1.0, 0.25, 0.25, 0.25, 0.25, -0.25, -0.25]))
    conditional("pid_ci_filter",
                {"ki": 4.0, "kd": 0.25, "limit_out": 1.0,
                 "d_filter_Tf": 0.125},
                [(1.0, 0.0, 0.125, -8.0, 1.0, 0.0, 0.0),
                 (1.25, 0.25, 0.125, 8.0, 1.0, 0.0, 0.0),
                 (1.5, 0.5, 0.125, 0.0, 0.0, 0.0, 0.0),
                 (1.75, 0.75, 0.125, -8.0, 1.0, 0.0, 0.0),
                 (0.0, 1.0, 0.125, 0.0, 0.0, 0.0, 0.0),
                 (0.25, 1.25, 0.125, 0.0, 0.0, 0.0, 0.0)])
    conditional("pid_ci_separation_clamp",
                {"kp": 2.0, "ki": 8.0, "limit_out": 1.0,
                 "limit_i": 0.125, "thresh_i_sep": 0.5},
                rows_for([1.0, 0.25, 0.5, -2.0, 0.0, 0.0]))
    feedback_rows = [
        (cmd, 0.0, 0.125, 0.0, 0.0, pos, neg)
        for cmd, pos, neg in [(1.0, 1, 0), (-1.0, 1, 0), (-1.0, 1, 0),
                              (-1.0, 0, 1), (1.0, 1, 1), (1.0, 1, 1),
                              (1.0, 0, 0), (0.0, 1, 1)]
    ]
    conditional("pid_ci_external", {"ki": 2.0, "limit_out": 0.0}, feedback_rows)
    conditional("pid_ci_external_negative_ki", {"ki": -2.0, "limit_out": -1.0}, feedback_rows)
    conditional("pid_ci_combined_limits", {"kp": 4.0, "ki": -2.0, "limit_out": 1.0},
                [(cmd, 0.0, 0.125, 0.0, 0.0, pos, neg)
                 for cmd, pos, neg in [(1.0, 0, 1), (1.0, 0, 0),
                                       (-1.0, 0, 0), (-1.0, 1, 0)]])
    conditional("pid_ci_disabled", {"conditional_integration": 0.0,
                                     "kp": 2.0, "ki": 4.0, "limit_out": 1.0}, feedback_rows)
    conditional("pid_ci_unlimited", {"ki": 2.0, "limit_out": 0.0},
                rows_for([1.0] * 7 + [-1.0] * 8))
    conditional("pid_ci_dt_guard", {"kp": 2.0, "limit_out": 1.0},
                [(1.0, 0.0, dt, 0.0, 0.0, 0.0, 0.0)
                 for dt in [0.0, 0.125, -1.0, 0.5, 0.75, 0.125]])
    # Initialization fixtures follow the published seed contract. Each trajectory
    # is checked separately with exact Fraction arithmetic before golden delivery.
    def initialized(name, params, seed, rows):
        config = {"conditional_integration": 0.0, **params}
        config.update({"initial_" + key: value for key, value in zip(
            ("error_prev", "measure_prev", "integral", "d_filter_output", "output"), seed)})
        add(name, "pid_initialized", config, rows)

    initialized("pid_init_measure", {"kd": 0.5}, (0.0, 4.0, 0.0, 0.0, 0.0),
                [(4.0, 4.0, 0.125, 0.0, 0, 0, 0),
                 (4.0, 4.25, 0.125, 0.0, 0, 0, 0)])
    initialized("pid_init_filter",
                {"kp": 1.0, "ki": 2.0, "kd": 0.25, "d_filter_Tf": 0.125,
                 "limit_out": 2.0, "limit_i": 1.0},
                (0.25, 4.0, 0.125, 0.5, 0.5),
                [(5.0, 4.0, 0.125, 0.0, 0, 0, 0),
                 (5.25, 4.25, 0.125, -2.0, 1, 0, 0),
                 (4.25, 4.25, 0.125, 0.0, 0, 0, 0)])
    initialized("pid_init_trapezoid", {"ki": 2.0}, (1.0, 0.0, 0.25, 0.0, 0.25),
                rows_for([0.5, 0.5, -0.5, -0.5]))
    initialized("pid_init_conditional",
                {"kp": 1.0, "ki": 4.0, "limit_out": 1.0, "limit_i": 0.5,
                 "conditional_integration": 1.0}, (1.0, 2.0, 0.5, 0.0, 1.0),
                [(3.0, 2.0, 0.125, 0.0, 0, 0, 0),
                 (1.0, 2.0, 0.125, 0.0, 0, 0, 0),
                 (1.0, 2.0, 0.125, 0.0, 0, 0, 0),
                 (3.0, 2.0, 0.125, 0.0, 0, 1, 0)])
    initialized("pid_init_separation",
                {"ki": 4.0, "limit_i": 0.5, "thresh_i_sep": 0.5},
                (2.0, 2.0, 0.125, 0.0, 0.125),
                [(4.0, 2.0, 0.125, 0.0, 0, 0, 0),
                 (2.25, 2.0, 0.125, 0.0, 0, 0, 0),
                 (1.75, 2.0, 0.125, 0.0, 0, 0, 0)])
    initialized("pid_init_unlimited",
                {"kp": 2.0, "ki": 2.0, "kd": 0.25, "d_filter_Tf": 0.125,
                 "limit_out": -1.0, "limit_i": 0.0},
                (-1.0, 2.0, 2.0, 0.5, 3.0),
                [(1.0, 2.0, 0.125, 0.0, 0, 0, 0),
                 (2.0, 2.0, 0.125, 0.0, 0, 0, 0)])

    # FF fixtures use dyadic inputs; Fraction independently checks full traces.
    def feedforward(name, params, rows, seed=None):
        config = {"conditional_integration": 0.0, **params}
        if seed is not None:
            config.update({"initial_" + key: value for key, value in zip(
                ("error_prev", "measure_prev", "integral", "d_filter_output", "output"), seed)})
        add(name, "pid_feedforward", config, rows)

    def ff_rows(pairs):
        return [(cmd, 0.0, 0.125, 0.0, 0, 0, 0, ff) for cmd, ff in pairs]

    feedforward("pid_ff_dynamic", {}, ff_rows([(0, ff) for ff in (0.5, 1, 1, -0.25, 0)]))
    feedforward("pid_ff_cancellation", {"kp": 4, "limit_out": 2},
                ff_rows([(1, -3), (-1, 3), (1, 0), (-1, 0)]))
    for sign in (1, -1):
        feedforward("pid_ff_boundary_" + ("pos" if sign > 0 else "neg"),
                    {"ki": 2, "limit_out": 1, "conditional_integration": 1},
                    ff_rows([(sign, sign), (sign, sign * 0.5),
                             (sign, sign * 0.75), (-sign, sign * 0.75),
                             (-sign, sign * 0.75)]))
    feedforward("pid_ff_cross_recover", {"ki": 2, "limit_out": 0.25,
                                          "conditional_integration": 1},
                ff_rows([(1, 0.25), (1, 0.0625), (1, 0.0625),
                         (-1, 0.0625), (-1, 0.0625), (0, 0)]))
    feedforward("pid_ff_negative_ki", {"ki": -2, "limit_out": 1,
                                        "conditional_integration": 1},
                ff_rows([(1, -1), (1, -0.5), (1, -0.75),
                         (-1, -0.75), (-1, -0.75)]))
    feedback = [(1, 0, 0.125, 0, 0, 1, 0, 0.5),
                (-1, 0, 0.125, 0, 0, 0, 1, -0.5),
                (-1, 0, 0.125, 0, 0, 1, 1, 0.25),
                (1, 0, 0.125, 0, 0, 0, 0, -0.25)]
    feedforward("pid_ff_external", {"ki": 2, "conditional_integration": 1}, feedback)
    feedforward("pid_ff_ci_disabled", {"ki": 2, "limit_out": 0.5}, feedback)
    feedforward("pid_ff_separation", {"kp": 1, "ki": 8, "limit_out": 2,
                                       "limit_i": 0.125, "thresh_i_sep": 0.5,
                                       "conditional_integration": 1},
                ff_rows([(1, 0.5), (0.25, 0.5), (-2, -1), (0, 0)]))
    feedforward("pid_ff_filter_init",
                {"kp": 1, "ki": 2, "kd": 0.25, "d_filter_Tf": 0.125,
                 "limit_out": 2, "conditional_integration": 1},
                [(0.5, 0.25, 0.125, 0, 0, 0, 0, 0.5),
                 (0.75, 0.5, 0.125, -2, 1, 0, 0, 1),
                 (0.5, 0.5, 0.125, 0, 0, 0, 0, -0.5)],
                seed=(0.25, 0.25, 0.125, 0.5, 0.5))
    feedforward("pid_ff_dt_guard", {"kp": 1, "limit_out": 1},
                [(0.5, 0, dt, 0, 0, 0, 0, ff) for dt, ff in
                 ((0, 0.5), (0.125, -0.5), (0.75, 1), (0.5, 0))])
    # Signed intervals: exact dyadic trajectories independently verified with Fraction.
    def ranges(out=None, integral=None, **settings):
        for prefix, interval in (("out", out), ("i", integral)):
            if interval is not None:
                settings.update({prefix + "_enabled": 1, prefix + "_lower": interval[0],
                                 prefix + "_upper": interval[1]})
        return settings

    feedforward("pid_range_clamp", ranges((-2, 4), kp=1),
                ff_rows([(x, 0) for x in (-8, -2, 0, 4, 8, 1)]))
    feedforward("pid_range_i_clamp", ranges(integral=(-0.5, 1), ki=8),
                ff_rows([(x, 0) for x in (1, 1, 1, -1, -1, -1, -1, 1)]))
    for name, interval in (("positive", (0, 2)), ("negative", (-2, 0)), ("zero", (0, 0))):
        feedforward("pid_range_" + name, ranges(interval, kp=1),
                    ff_rows([(x, 0) for x in (-4, 0, 4, 1, -1)]))
        feedforward("pid_range_ci_" + name, ranges(interval, ki=4, conditional_integration=1),
                    ff_rows([(x, ff) for x, ff in
                             ((1, 0), (1, interval[1]), (-1, interval[0]),
                              (-1, 0), (1, 0), (0, 0))]))
    feedforward("pid_range_i_zero", ranges(integral=(0, 0), kp=1, ki=4),
                ff_rows([(x, 0) for x in (1, 1, -1, -1, 0)]))
    for name, gain in (("ci", 4), ("negative_ki", -4)):
        feedforward("pid_range_" + name, ranges((-0.5, 1), ki=gain, conditional_integration=1),
                    ff_rows([(x, ff) for x, ff in
                             ((1, 1), (-1, -0.5), (-1, -0.5), (1, 1),
                              (1, 0), (1, 0), (1, 0), (-1, 0), (-1, 0), (-1, 0))]))
    feedforward("pid_range_external", ranges((-0.5, 1), ki=4, conditional_integration=1),
                [(x, 0, 0.125, 0, 0, pos, neg, ff) for x, pos, neg, ff in
                 ((1, 1, 0, 0), (-1, 0, 1, 0), (-1, 1, 0, -0.5),
                  (1, 0, 1, 1), (1, 1, 1, 0), (0, 0, 0, 0))])
    feedforward("pid_range_separation", ranges((-0.5, 1), (-0.25, 0.5),
                                              ki=8, thresh_i_sep=0.5, conditional_integration=1),
                ff_rows([(x, ff) for x, ff in ((2, 1), (0.25, 0), (-2, -0.5), (-0.25, 0))]))
    feedforward("pid_range_ff_cancellation", ranges((0, 2), (-1, 0.5), kp=4),
                ff_rows([(1, -3), (-1, 5), (1, -5), (-1, 7)]))
    feedforward("pid_range_init", ranges((0, 2), (-0.5, 1),
                                       kp=1, ki=2, kd=0.25, d_filter_Tf=0.125),
                [(0.5, 0.25, 0.125, -2, 1, 0, 0, 2),
                 (0.75, 0.5, 0.125, 2, 1, 0, 0, -2),
                 (0.5, 0.5, 0.125, 0, 0, 0, 0, 0)],
                seed=(0.25, 0.25, -0.5, 0.5, 2))

    # Fixed dyadic scalar inputs; Fraction validation proves exactness.
    math_rows = []
    for rate in (-2, 0, 1.5):
        for elapsed in (0, 0.5, 2):
            math_rows.append((0, rate, elapsed, 0))
    for rate in (-2, 0, 1.5):
        for accel in (-2, 0, 2):
            for elapsed in (0, 0.5, 2):
                math_rows.extend(((1, rate, accel, elapsed),
                                  (3, rate, accel, elapsed)))
    for initial, final in ((0, 2), (2, 0), (-1, 1), (-2, -1), (1.5, 1.5)):
        for accel in (-2, 2):
            math_rows.extend(((2, initial, final, accel),
                              (5, initial, final, accel)))
    for total_span in (-4, 0, 3):
        for rate in (-2, 2):
            math_rows.append((4, total_span, rate, 0))
    add("trapezoid_math", "kinematic_math", {}, math_rows)

    # Inputs are fixed independently of the DUT; stopping-point classification
    # uses Fraction and trajectory integration uses the Decimal energy model.
    boundary_cases = [
        ("n10", 0, float.fromhex("0x1.8f9c18p-7"), 1, 41,
         (0, 0.01, 0.02439, 0.024394, 0.024395, 0.0244, 0.03)),
        ("n10_next", 0, float.fromhex("0x1.8f9c1ap-7"), 1, 41,
         (0, 0.000001, 0.01, 0.02439, 0.0244, 0.03)),
        ("span_tail", 2**-27, 0.5, 1, 1,
         (0, 0.5, 1, 1.00004, 1.0001, 1.001)),
        ("product_tail", 0, 0.5+2**-23, 1+2**-23, 1,
         (0, 0.5, 1, 1.000001, 1.01)),
    ]
    for name, start, target, rate, accel, samples in boundary_cases:
        for sign in (1, -1):
            params = dict(start=float(F32(sign*start)), target=float(F32(sign*target)),
                          start_rate=float(F32(sign*rate)), max_rate=2, max_accel=accel)
            add("trapezoid_boundary_" + name + ("_pos" if sign > 0 else "_neg"),
                "trapezoid_boundary", params, [(float(F32(t)),) for t in samples])

    # Prescribed analytic phases, not timings obtained from a planner.
    # With accel=1: peak=initial_rate+t_accel; area=sum((v0+v1)*t/2).
    # Fraction validation checks each endpoint, limit and exact sample.
    fixtures = [
        ("cruise", 0, 8, 0, 1, (2, 2, 2)),
        ("cruise_negative", 0, -8, 0, -1, (2, 2, 2)),
        ("triangle", 0, 1, 0, 1, (1, 0, 1)),
        ("initial_rate", 0, 1.75, 1, 1, (0.5, 0, 1.5)),
        ("crossing", 0, 0.25, 1, -1, (1.5, 0, 0.5)),
        ("crossing_negative", 0, -0.25, -1, 1, (1.5, 0, 0.5)),
        ("crossing_shifted", 4, 4.25, 1, -1, (1.5, 0, 0.5)),
        ("braking_boundary", 0, 0.5, 1, 1, (0, 0, 1)),
        ("initial_away", 0, 3.5, -1, 1, (3, 0, 2)),
        ("stationary", 4, 4, 0, 0, (0, 0, 0)),
    ]
    for name, start, target, rate, accel, durations in fixtures:
        params = dict(start=start, target=target, start_rate=rate, max_rate=2, max_accel=1,
                      phase_accel=accel, t_accel=durations[0], t_cruise=durations[1], t_brake=durations[2])
        # Quarter-second sampling through the endpoint and one held sample.
        add("trapezoid_" + name, "trapezoid_core", params,
            [(k / 4,) for k in range(int(4 * sum(durations)) + 2)])

    # Hysteresis inputs are prescribed dyadic probes; Fraction independently
    # validates the two-state transition table and complete numerical trajectory.
    errors = [0.5, 1, 1.25, 0.875, 1, 0.75, 0.875, 1.25, -0.875, -0.75,
              1.25, 0, 0.875, 1, 1.25, 1, 0.875, 0.75]
    base = dict(ki=8, thresh_i_sep=1, thresh_i_resume=0.75, i_sep_hysteresis=1)
    for name, config, sign in (
            ("positive", base, 1), ("negative", base, -1),
            ("disabled", {**base, "i_sep_hysteresis": 0}, 1),
            ("zero_resume", {**base, "thresh_i_resume": 0}, 1),
            ("conditional", {**base, "conditional_integration": 1, "limit_i": 0.5}, 1),
            ("filter", {**base, "kp": 1, "kd": 0.5, "d_filter_Tf": 0.125}, 1)):
        rows = [(sign*error, 0, 0.125, 0, 0, int(name == "conditional" and index % 2 == 0), 0, 0)
                for index, error in enumerate(errors)]
        feedforward("pid_hysteresis_" + name, config, rows)

    # Backward-Euler integral feedback: exact dyadic gain dt/(Tt+dt)=1/2.
    errors_bc = [2, 2, 2, 0.5, 0.5, 0, 0, -0.5, -2, -2, -0.5, 0]
    base_bc = dict(kp=2, ki=4, limit_out=1, back_calculation_Tt=0.125)
    for name, config, sign, seed in (
            ("positive", base_bc, 1, None), ("negative", base_bc, -1, None),
            ("disabled", {**base_bc, "back_calculation_Tt": 0}, 1, None),
            ("conditional", {**base_bc, "conditional_integration": 1}, 1, None),
            ("separation", {**base_bc, "thresh_i_sep": 0.5}, 1, None),
            ("hysteresis", {**base_bc, "thresh_i_sep": 1, "thresh_i_resume": 0.75, "i_sep_hysteresis": 1}, 1, None),
            ("i_limit", {**base_bc, "limit_i": 0.5}, 1, None),
            ("initialized", {**base_bc, "ki": 0, "kp": 0}, 1,
             (0, 0, 4, 0, 1))):
        rows = [(sign*error, 0, 0.125, 0, 0, 0, 0, 0.25 if name == "i_limit" else 0)
                for error in errors_bc]
        feedforward("pid_back_calculation_" + name, config, rows, seed)

    # Actual-output tracking, followed by ordinary control on prescribed inputs.
    base_tracking = dict(kp=2, ki=4, kd=0.5, d_filter_Tf=0.125, limit_out=4, limit_i=8,
                         back_calculation_Tt=0.125,
                         conditional_integration=1, thresh_i_sep=1, thresh_i_resume=0.75, i_sep_hysteresis=1)
    trace_tracking = [(1.25, 0.25, 1), (0.875, -0.5, 1), (0.5, 0.75, 1),
                      (0.25, 0, 1), (-0.875, -0.25, 1), (0.25, 0, 0)]
    for name, sign in (("positive", 1), ("negative", -1)):
        rows = [(sign*cmd, 0, 0.125, sign*0.25, 1, 1, 1, sign*0.125, active, sign*actual)
                for cmd, actual, active in trace_tracking]
        add("pid_tracking_"+name, "pid_tracking", base_tracking, rows)
    for name, params, trace in (
            ("memory", dict(ki=4, thresh_i_sep=1, thresh_i_resume=0.75, i_sep_hysteresis=1),
             [(1.25, 0, 0), (0.5, 0.5, 1), (0.875, 0, 0), (0.75, 0, 0), (0.875, 0.25, 1), (1, 0, 0)]),
            ("disabled", dict(kp=1, ki=4, limit_out=1), [(0.5, 7, 0), (0.25, -7, 0), (0, 2, 0)]),
            ("i_boundary", dict(limit_i=0.5, limit_out=1), [(0, 0.5, 1), (0, -0.5, 1), (0, 0, 0)])):
        rows=[(cmd,0,0.125,0,0,0,0,0,active,actual) for cmd,actual,active in trace]
        add("pid_tracking_"+name,"pid_tracking",dict(conditional_integration=0,**params),rows)
    add("pid_tracking_dt_guard","pid_tracking",dict(kp=1,conditional_integration=0),
        [(0.5,0,1,0,0,0,0,0,1,0.5),(0.5,0,0.125,0,0,0,0,0,1,0.25)])

    for case in cases:
        if not case["component"].startswith("pid"):
            continue
        for old, prefix in (("limit_out", "out"), ("limit_i", "i")):
            magnitude = case["params"].pop(old, 0)
            case["params"].setdefault(prefix + "_enabled", int(magnitude > 0))
            case["params"].setdefault(prefix + "_lower", -magnitude if magnitude > 0 else 0)
            case["params"].setdefault(prefix + "_upper", magnitude if magnitude > 0 else 0)
    return cases


def make_pid(p, dtype):
    return PID(p.get("kp", 0), p.get("ki", 0), p.get("kd", 0),
               out_range=(p["out_enabled"], p["out_lower"], p["out_upper"]),
               i_range=(p["i_enabled"], p["i_lower"], p["i_upper"]),
               thresh_i_sep=p.get("thresh_i_sep", 0),
               d_filter_Tf=p.get("d_filter_Tf", 0), dtype=dtype,
               conditional_integration=bool(p.get("conditional_integration", 0)),
               thresh_i_resume=p.get("thresh_i_resume", 0), i_sep_hysteresis=bool(p.get("i_sep_hysteresis", 0)),
               back_calculation_Tt=p.get("back_calculation_Tt", 0))


def run_case(case, dtype):
    p = case["params"]
    if case["component"] == "kinematic_math":
        return [float(kinematic_math(*row, dtype=dtype)) for row in case["rows"]]
    if case["component"] == "pid":
        inst = make_pid(p, dtype)
        outputs = []
        for index, (c, m, dt) in enumerate(case["rows"]):
            if "retune_step" in p and index == p["retune_step"]:
                inst.set_gains(p["retune_kp"], p["retune_ki"], p["retune_kd"])  # 下一拍之前在线改增益
            outputs.append(float(inst.calc(c, m, dt)))
        return outputs
    if case["component"] == "lpf":
        inst = LPF(p["Tf"], dtype=dtype)
        return [float(inst.calc(raw, dt)) for raw, dt in case["rows"]]
    if case["component"] == "ramp":
        inst = Ramp(p["max_rate"], dtype=dtype)
        return [float(inst.calc(cmd, dt)) for cmd, dt in case["rows"]]
    if case["component"] == "smooth_planner":
        inst = SmoothPlanner(p["max_rate"], p["Tf"], dtype=dtype)
        return [float(inst.calc(cmd, dt)) for cmd, dt in case["rows"]]
    if case["component"] == "deadzone":
        inst = Deadzone(p.get("range", 0.0), p.get("soft", 1.0) != 0.0, dtype=dtype)
        return [float(inst.calc(row[0])) for row in case["rows"]]
    if case["component"] == "pid_ports":
        inst = make_pid(p, dtype)
        return [float(inst.calc(r[0], r[1], r[2], measure_dot=r[3])) for r in case["rows"]]
    raise ValueError(f"未知组件：{case['component']}")


def run_pid_flags(case, dtype):
    """观测用例：每拍返回 [输出, out_sat, i_sat] —— 标志逐拍从 oracle 读，不由被测对象算。"""
    p = case["params"]
    inst = make_pid(p, dtype)
    out = []
    for c, m, dt in case["rows"]:
        y = float(inst.calc(c, m, dt))
        out.append([y, 1.0 if inst.out_saturated else 0.0, 1.0 if inst.i_saturated else 0.0])
    return out


def param_str(params):
    return " ".join(f"{k}={v}" for k, v in params.items())


def run_pid_conditional(case, dtype):
    p = case["params"]
    inst = make_pid(p, dtype)
    if "initial_output" in p:
        seed = {name: p["initial_" + name] for name in
                ("error_prev", "measure_prev", "integral", "d_filter_output", "output")}
        assert inst.initialize(**seed), "Golden initialization must succeed"
    result = []
    for row in case["rows"]:
        cmd, measure, dt, derivative, use_derivative, pos, neg = row[:7]
        ff = row[7] if case["component"] in ("pid_feedforward", "pid_tracking") else 0.0
        output = inst.calc(cmd, measure, dt,
                           measure_dot=derivative if use_derivative else None,
                           limit_pos=bool(pos), limit_neg=bool(neg), feedforward=ff,
                           tracking=bool(row[8]) if case["component"] == "pid_tracking" else False,
                           tracking_output=row[9] if case["component"] == "pid_tracking" else 0)
        values = [float(output), float(inst.error), float(inst.p_term),
                  float(inst.i_term), float(inst.d_term)]
        if case["component"] in ("pid_feedforward", "pid_tracking"):
            values.append(float(inst.ff_term))
        result.append(values + [
                       float(inst.out_saturated), float(inst.i_saturated),
                       float(inst.i_frozen), float(inst.dt_rejected), float(inst.i_blocked)]
                      + ([float(inst.tracking)] if case["component"] == "pid_tracking" else []))
    return result


def snapshot_cases():
    names = {"pid_tracking_positive", "pid_tracking_negative", "pid_tracking_memory", "pid_tracking_dt_guard",
             "pid_back_calculation_i_limit", "pid_hysteresis_filter", "pid_init_filter"}
    selected = [case for case in build_cases() if case["name"] in names]
    assert len(selected) == len(names)
    return selected


def snapshot_values(inst):
    return list(map(float, (inst.integral, inst.error_prev, inst.measure_prev, inst.d_filter.prev,
        inst.last_output, inst.integral_frozen, inst.error, inst.p_term, inst.d_term, inst.i_term,
        inst.last_output, inst.ff_term, inst.out_saturated, inst.i_saturated, inst.i_frozen,
        inst.dt_rejected, inst.i_blocked, inst.tracking, inst.input_fault)))


def reference_snapshot_pairs(case, dtype):
    p = case["params"]
    inst = make_pid(p, dtype)
    if "initial_output" in p:
        assert inst.initialize(**{key: p["initial_" + key] for key in
                                  ("error_prev", "measure_prev", "integral", "d_filter_output", "output")})
    pairs = []
    for row in case["rows"]:
        data = list(row)
        if case["component"] not in ("pid_feedforward", "pid_tracking"):
            data.append(0)
        if case["component"] != "pid_tracking":
            data.extend((0, 0))
        before = snapshot_values(inst)
        inst.calc(data[0], data[1], data[2], measure_dot=data[3] if data[4] else None,
                  limit_pos=bool(data[5]), limit_neg=bool(data[6]), feedforward=data[7],
                  tracking=bool(data[8]), tracking_output=data[9])
        assert not inst.input_fault
        pairs.append(before + list(map(float, data)) + snapshot_values(inst))
    return pairs


def write_pid_snapshots(oracle_sha):
    import math
    directory = os.path.join(GOLDEN_DIR, "pid_snapshot")
    os.makedirs(directory, exist_ok=True)
    for case in snapshot_cases():
        pairs64 = reference_snapshot_pairs(case, F64)
        pairs32 = reference_snapshot_pairs(case, F32)
        assert pairs32 == pairs64
        assert all(math.copysign(1, a) == math.copysign(1, b)
                   for left, right in zip(pairs32, pairs64) for a, b in zip(left, right) if a == b == 0)
        path = os.path.join(directory, case["name"] + ".csv")
        with open(path, "w", encoding="utf-8") as file:
            file.write("# ctlkit-pid-snapshot v1\n# oracle: oracle/refctl.py\n")
            file.write(f"# oracle-sha256: {oracle_sha}\n# params: {param_str(case['params'])}\n# tol: 0\n")
            file.write("# columns: before[19] input[10] after[19]\n")
            for pair in pairs64:
                assert len(pair) == 48
                file.write(" ".join(map(repr, pair)) + "\n")


def main():
    oracle_sha = hashlib.sha256(open(os.path.join(HERE, "refctl.py"), "rb").read()).hexdigest()[:12]
    os.makedirs(GOLDEN_DIR, exist_ok=True)

    print(f"oracle sha256[:12] = {oracle_sha}")
    print(f"{'case':28s} {'component':15s} {'rows':>4s} {'dev(f32-f64)':>13s} {'scale':>8s} {'tol':>10s}")

    for case in build_cases():
        if case["component"] == "trapezoid_boundary":
            p = case["params"]
            exp64 = [boundary_trapezoid(p["start"], p["target"], p["start_rate"],
                     p["max_rate"], p["max_accel"], row[0]) for row in case["rows"]]
            # Field budgets are analytic gamma_n bounds, not a float32 DUT fit.
            dev = 0.0
            scale = max(1.0, max(abs(v) for row in exp64 for v in row[:6]))
        elif case["component"] == "trapezoid_core":
            p = case["params"]
            durations = [p[key] for key in ("t_accel", "t_cruise", "t_brake")]
            exp64 = [prescribed_trapezoid(p["start"], p["start_rate"], p["phase_accel"], durations, row[0], F64)
                     for row in case["rows"]]
            exp32 = [prescribed_trapezoid(p["start"], p["start_rate"], p["phase_accel"], durations, row[0], F32)
                     for row in case["rows"]]
            dev = max(abs(a - b) for ra, rb in zip(exp32, exp64) for a, b in zip(ra, rb))
            scale = max(1.0, max(abs(v) for row in exp64 for v in row))
            assert dev == 0.0, "Prescribed dyadic phases must be exact"
        elif case["component"] in ("pid_conditional", "pid_initialized", "pid_feedforward", "pid_tracking"):
            exp64 = run_pid_conditional(case, F64)
            exp32 = run_pid_conditional(case, F32)
            numeric = 6 if case["component"] in ("pid_feedforward", "pid_tracking") else 5
            dev = max(abs(a[j] - b[j]) for a, b in zip(exp32, exp64) for j in range(numeric))
            scale = max(1.0, max(abs(value) for row in exp64 for value in row[:numeric]))
            assert dev == 0.0, "Dyadic state fixtures must be exactly representable"
            assert all(a[numeric:] == b[numeric:] for a, b in zip(exp32, exp64))
        elif case["component"] == "pid_flags":
            e64 = run_pid_flags(case, F64)
            e32 = run_pid_flags(case, F32)
            exp64 = e64
            dev = max(abs(a[0] - b[0]) for a, b in zip(e32, e64))   # 只拿模拟通道推容差；标志是 0/1，精确比对
            scale = max(1.0, max(abs(r[0]) for r in exp64))
        else:
            exp64 = [[v] for v in run_case(case, F64)]
            exp32 = [[v] for v in run_case(case, F32)]
            dev = max(abs(a[0] - b[0]) for a, b in zip(exp32, exp64))
            scale = max(1.0, max(abs(r[0]) for r in exp64))
        # Fraction validation proves these dyadic trajectories exact; zero
        # rounding deviation needs no absolute floor. Legacy budgets stay intact.
        tol = 0.0 if case["component"] in ("pid_conditional", "pid_initialized", "pid_feedforward", "kinematic_math", "trapezoid_core", "trapezoid_boundary") else SAFETY * dev + ABS_FLOOR * scale

        if case["component"] == "kinematic_math":
            assert dev == 0.0, "Exact scalar fixtures must have zero rounding deviation"

        path = os.path.join(GOLDEN_DIR, case["name"] + ".csv")
        with open(path, "w", encoding="utf-8") as f:
            f.write("# ctlkit-golden v1\n")
            f.write(f"# case: {case['name']}\n")
            f.write(f"# component: {case['component']}\n")
            f.write(f"# oracle: oracle/refctl.py\n")
            f.write(f"# oracle-sha256: {oracle_sha}\n")
            f.write(f"# params: {param_str(case['params'])}".rstrip() + "\n")
            f.write(f"# tol: {tol!r}\n")
            f.write(f"# dev: {dev!r}\n")
            f.write(f"# scale: {scale!r}\n")
            cols = {"trapezoid_boundary": "elapsed value rate accel t_accel t_cruise t_brake tol_value tol_rate tol_time",
                    "trapezoid_core": "elapsed value rate accel",
                    "kinematic_math": "operation first second third expected",
                    "pid": "cmd measure dt expected",
                    "lpf": "raw dt expected",
                    "ramp": "cmd dt expected",
                    "smooth_planner": "cmd dt expected",
                    "deadzone": "error expected",
                    "pid_flags": "cmd measure dt expected out_sat i_sat",
                    "pid_ports": "cmd measure dt measure_dot expected",
                    "pid_conditional": "cmd measure dt measure_dot use_measure_dot limit_pos limit_neg "
                                       "expected error p_term integral d_term out_sat i_sat i_frozen dt_rejected i_blocked",
                    "pid_initialized": "cmd measure dt measure_dot use_measure_dot limit_pos limit_neg "
                                       "expected error p_term integral d_term out_sat i_sat i_frozen dt_rejected i_blocked",
                    "pid_feedforward": "cmd measure dt measure_dot use_measure_dot limit_pos limit_neg feedforward "
                                       "expected error p_term integral d_term ff_term out_sat i_sat i_frozen dt_rejected i_blocked"
                    ,"pid_tracking": "cmd measure dt measure_dot use_measure_dot limit_pos limit_neg feedforward tracking tracking_output "
                                     "expected error p_term integral d_term ff_term out_sat i_sat i_frozen dt_rejected i_blocked tracking_active"
                    }[case["component"]]
            f.write(f"# columns: {cols}\n")
            for row, exp in zip(case["rows"], exp64):
                f.write(" ".join([repr(float(v)) for v in row] + [repr(v) for v in exp]) + "\n")

        print(f"{case['name']:28s} {case['component']:15s} {len(case['rows']):4d} "
              f"{dev:13.3e} {scale:8.3f} {tol:10.3e}")

    write_pid_snapshots(oracle_sha)
    print(f"\n✅ 已写入 {len(build_cases())} 个黄金向量 → {os.path.relpath(GOLDEN_DIR, ROOT)}/")
    import subprocess
    subprocess.run([sys.executable, os.path.join(HERE, "gen_trapezoid_rounding.py")], check=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
