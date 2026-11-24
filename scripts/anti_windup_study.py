#!/usr/bin/env python3
"""PID 抗饱和策略对比仿真，为 docs/shared/research/anti_windup.md 生成证据表。

被控对象是一阶惯性环节加执行器饱和，控制器使用 oracle/refctl.py 的 PID 参考实现
（float32，与 C++ 黄金向量一致）。结论只用于定性比较各策略，不替代实机验收。

    python3 scripts/anti_windup_study.py            # 打印证据表
    python3 scripts/anti_windup_study.py --write    # 写回研究文档的生成区块
    python3 scripts/anti_windup_study.py --check    # 文档与重新计算结果不一致时失败

依赖与 oracle 相同（numpy），版本见 oracle/requirements.txt。
"""
import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "oracle"))
from refctl import F32, PID, Ramp  # noqa: E402

DOC = ROOT / "docs/shared/research/anti_windup.md"
BEGIN = "<!-- anti_windup_study:begin -->"
END = "<!-- anti_windup_study:end -->"

# 被控对象：tau·dv/dt = -v + gain·(u_applied - load)，u 为归一化执行量。
DT = 0.001
TAU = 0.1
GAIN = 1.0
U_MAX = 1.0
# λ 整定（IMC）：kp = tau/(gain·λ)，Ti = tau。λ 取开环时间常数的 1/5，属于偏激进的速度环整定。
LAMBDA = 0.02
KP = TAU / (GAIN * LAMBDA)
TI = TAU
KI = KP / TI

STRATEGIES = [
    ("仅输出限幅", {}),
    ("积分限幅 i_range=1", dict(i_range=(True, -U_MAX, U_MAX))),
    ("积分分离 阈值0.2", dict(thresh_i_sep=0.2)),
    ("条件积分", dict(conditional_integration=True)),
    ("反算 Tt=Ti", dict(back_calculation_Tt=TI)),
    ("反算 Tt=Ti/4", dict(back_calculation_Tt=TI / 4)),
    ("条件积分+反算 Tt=Ti", dict(conditional_integration=True, back_calculation_Tt=TI)),
]


def make_pid(options, out_limit=U_MAX):
    return PID(KP, KI, 0.0, out_range=(True, -out_limit, out_limit), dtype=F32, **options)


def simulate(options, duration, reference, load=lambda t: 0.0, actuator_limit=U_MAX,
             command_rate=None, use_ports=False):
    """返回 (时间, 参考, 速度, 积分) 序列；端口模式按上一拍请求与实际执行量判断受限方向。"""
    pid = make_pid(options)
    shaper = Ramp(command_rate, F32) if command_rate else None
    decay = math.exp(-DT / TAU)
    speed = 0.0
    limit_pos = limit_neg = False
    rows = []
    for step in range(int(round(duration / DT))):
        t = step * DT
        target = reference(t)
        command = float(shaper.calc(target, DT)) if shaper else target
        requested = float(pid.calc(command, speed, DT, limit_pos=limit_pos, limit_neg=limit_neg))
        applied = min(actuator_limit, max(-actuator_limit, requested))
        if use_ports:
            limit_pos, limit_neg = requested > applied, requested < applied
        # 一阶对象零阶保持精确离散。
        speed = decay * speed + (1.0 - decay) * GAIN * (applied - load(t))
        rows.append((t + DT, target, speed, float(pid.integral)))
    return rows


def settle_text(rows, start, target, band):
    """start 之后最后一次离开 ±band 的时刻（相对 start）；仿真结束仍在带外时如实标注。"""
    last = start
    for t, _, v, _ in rows:
        if t > start and abs(v - target) > band:
            last = t
    if abs(rows[-1][2] - target) > band:
        return f"未进入（>{(rows[-1][0] - start) * 1000:.0f} ms）"
    return f"{(last - start) * 1000:.0f} ms"


def step_metrics(rows, target):
    peak = max(v for _, _, v, _ in rows)
    return {
        "超调": f"{max(0.0, peak - target) / target * 100:.1f}%",
        "2%调节时间": settle_text(rows, 0.0, target, 0.02 * target),
        "积分峰值": f"{max(abs(i) for *_, i in rows):.2f}",
    }


def recovery_metrics(rows, target, release):
    after = [r for r in rows if r[0] > release]
    peak = max(v for _, _, v, _ in after)
    return {
        "释放后超调": f"{max(0.0, peak - target) / target * 100:.1f}%",
        "恢复时间": settle_text(after, release, target, 0.02 * target),
        "积分峰值": f"{max(abs(i) for *_, i in rows):.2f}",
    }


def table(title, note, metrics_by_strategy):
    names = list(next(iter(metrics_by_strategy.values())).keys())
    lines = [f"### {title}", "", note, "", "| 策略 | " + " | ".join(names) + " |",
             "|---|" + "---|" * len(names)]
    for strategy, metrics in metrics_by_strategy.items():
        lines.append(f"| {strategy} | " + " | ".join(metrics[n] for n in names) + " |")
    return "\n".join(lines)


def build():
    step = lambda t: 0.8
    sections = [
        f"对象 tau={TAU} s、增益 {GAIN}，执行量饱和 ±{U_MAX}；dt={DT} s；"
        f"PI 按 λ={LAMBDA} s 整定（kp={KP:g}，ki={KI:g}，Ti={TI} s），D 项关闭。",
    ]
    sections.append(table(
        "A. 未整形的大阶跃给定",
        "参考值 0→0.8 直接阶跃；稳态所需执行量 0.8 可达，但起步误差使 P 项远超限幅。",
        {name: step_metrics(simulate(opt, 1.0, step), 0.8) for name, opt in STRATEGIES}))
    sections.append(table(
        "B. 参考值先经 Ramp 整形",
        "同一阶跃先经 4/s 的 Ramp（0.2 s 爬升），即起步整形放在 PID 之前。",
        {name: step_metrics(simulate(opt, 1.0, step, command_rate=4.0), 0.8) for name, opt in STRATEGIES}))
    load = lambda t: 0.8 if 0.5 <= t < 1.5 else 0.0
    sections.append(table(
        "C. 负载扰动造成持续饱和",
        "参考值恒为 0.5；0.5–1.5 s 加入 0.8 的负载，所需执行量 1.3 超过限幅，释放后观察恢复。",
        {name: recovery_metrics(simulate(opt, 2.5, lambda t: 0.5, load=load), 0.5, 1.5)
         for name, opt in STRATEGIES}))
    light_load = lambda t: 0.3 if 0.5 <= t < 1.5 else 0.0
    downstream = {}
    for name, options, ports in (
            ("仅输出限幅", {}, False),
            ("反算 Tt=Ti（看不到下游）", dict(back_calculation_Tt=TI), False),
            ("条件积分（无端口）", dict(conditional_integration=True), False),
            ("条件积分+方向端口", dict(conditional_integration=True), True),
            ("条件积分+方向端口+反算", dict(conditional_integration=True, back_calculation_Tt=TI), True)):
        rows = simulate(options, 2.5, lambda t: 0.5, load=light_load, command_rate=4.0,
                        actuator_limit=0.6, use_ports=ports)
        downstream[name] = recovery_metrics(rows, 0.5, 1.5)
    sections.append(table(
        "D. 下游另有更严的执行限幅",
        "PID 的 out_range 为 ±1，下游实际只能执行 ±0.6（如母线电压限制）。参考值经 4/s Ramp 升到 0.5，"
        "0.5–1.5 s 加入 0.3 的负载，所需执行量 0.8 只超过下游限幅、不触及 PID 内部限幅。"
        "端口模式由调用方比较上一拍请求与实际执行量，置 limit_pos_/limit_neg_。",
        downstream))
    return "\n\n".join(sections)


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--write", action="store_true")
    mode.add_argument("--check", action="store_true")
    args = parser.parse_args()
    generated = build()
    if not (args.write or args.check):
        print(generated)
        return 0
    text = DOC.read_text()
    if text.count(BEGIN) != 1 or text.count(END) != 1:
        raise SystemExit(f"{DOC} 缺少唯一的生成区块标记")
    head, rest = text.split(BEGIN)
    _, tail = rest.split(END)
    updated = f"{head}{BEGIN}\n{generated}\n{END}{tail}"
    if args.check:
        if updated != text:
            raise SystemExit("抗饱和证据表与重新计算结果不一致：运行 scripts/anti_windup_study.py --write")
        print("抗饱和证据表一致")
        return 0
    DOC.write_text(updated)
    print(f"已写入 {DOC.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
