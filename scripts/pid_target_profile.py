#!/usr/bin/env python3
"""PID 目标平台代码画像：交叉编译 PID 源码，为 docs/shared/research/pid_target_cost.md 生成证据表。

目标是 Cortex-M4F（硬浮点单精度），分别用 -Os 和 -O2 编译 PID 的每个翻译单元，
从反汇编和重定位里统计每个公开求解入口在同一组目标文件里能到达的代码。
这是静态画像，不是周期数：它数的是可达代码里有什么，不区分常走和不常走的分支。

    python3 scripts/pid_target_profile.py            # 打印证据表
    python3 scripts/pid_target_profile.py --write    # 写回研究文档的生成区块
    python3 scripts/pid_target_profile.py --check    # 文档与重新编译结果不一致时失败

需要 arm-none-eabi-g++ / objdump / nm / c++filt（可用 --prefix 换前缀）。
本机没有这套工具链，或版本和文档记录的不同，--check 以退出码 127 报告“无法验证”，
scripts/ci_local.py 把它记为未完整验证，而不是通过。
"""
import argparse
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / "docs/shared/research/pid_target_cost.md"
BEGIN = "<!-- pid_target_profile:begin -->"
END = "<!-- pid_target_profile:end -->"
UNVERIFIABLE = 127

SOURCES = ["pid/core/pid.cpp", "pid/solver/pid_solver.cpp"]
OPT_LEVELS = ["-Os", "-O2"]
# 目标与语言选项。这里不加 LTO：画像回答的是“不靠链接期优化时，库自己交出什么代码”。
# -ffp-contract=off 对应 pid/CMakeLists.txt 给 ctl_pid 加的私有选项。
TARGET_FLAGS = [
    "-std=c++17", "-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
    "-fno-exceptions", "-fno-rtti", "-ffunction-sections", "-fdata-sections", "-ffp-contract=off",
    "-DNDEBUG",
]
# 公开求解入口：按反修饰名的前缀匹配，每个前缀必须恰好命中一个函数。
ENTRIES = [
    ("PID::solve", "ctl::pid::PID::solve("),
    ("PID::solve_with_diagnostics", "ctl::pid::PID::solve_with_diagnostics("),
    ("Core::calc", "ctl::pid::Core::calc("),
]
CALL_RELOCATIONS = {"R_ARM_THM_CALL", "R_ARM_THM_JUMP24", "R_ARM_THM_JUMP19", "R_ARM_CALL",
                    "R_ARM_JUMP24"}
FUSED = {"vfma.f32", "vfms.f32", "vfnma.f32", "vfnms.f32"}
# 只在 dt 或配置变化时才运行的函数：这里的除法不在稳态（dt 不变）路径上。
PREPARE = "detail::prepare"
# 带缓存的入口：稳态路径不得有除法，也不得逐次校验配置。
CACHED_ENTRIES = {"PID::solve", "PID::solve_with_diagnostics"}
KERNEL = "detail::step"

FUNCTION_HEADER = re.compile(r"^[0-9a-f]+ <(?P<name>[^>]+)>:$")
INSTRUCTION = re.compile(r"^\s+[0-9a-f]+:\t(?:[0-9a-f]{4} ?){1,2}\s*\t(?P<mnemonic>\S+)")
RELOCATION = re.compile(r"^\s+[0-9a-f]+: (?P<kind>R_ARM_\w+)\t(?P<target>\S+)")


class Toolchain:
    def __init__(self, prefix):
        self.prefix = prefix
        self.tools = {tool: shutil.which(prefix + tool) for tool in ("g++", "objdump", "nm", "c++filt")}

    def missing(self):
        return [self.prefix + tool for tool, path in self.tools.items() if path is None]

    def run(self, tool, *args):
        result = subprocess.run([self.tools[tool], *args], capture_output=True, text=True)
        if result.returncode != 0:
            raise SystemExit(f"{self.prefix}{tool} 失败：\n{result.stderr}")
        return result.stdout

    def version(self):
        return self.run("g++", "--version").splitlines()[0].strip()


def parse_object(toolchain, path):
    """返回 {修饰名: {size, mnemonics, calls}}。"""
    sizes = {}
    for line in toolchain.run("nm", "-S", "--defined-only", str(path)).splitlines():
        fields = line.split()
        if len(fields) == 4 and fields[2] in "tTwW":
            sizes[fields[3]] = int(fields[1], 16)
    functions = {}
    current = None
    for line in toolchain.run("objdump", "-dr", str(path)).splitlines():
        header = FUNCTION_HEADER.match(line)
        if header:
            current = functions.setdefault(header["name"], {"mnemonics": [], "calls": []})
            continue
        if current is None:
            continue
        relocation = RELOCATION.match(line)
        if relocation:
            if relocation["kind"] in CALL_RELOCATIONS:
                current["calls"].append(relocation["target"])
            continue
        instruction = INSTRUCTION.match(line)
        if instruction:
            current["mnemonics"].append(instruction["mnemonic"])
    for name, function in functions.items():
        if name not in sizes:
            raise SystemExit(f"{path.name}: nm 没有给出 {name} 的大小")
        function["size"] = sizes[name]
    return functions


def text_bytes(toolchain, path):
    total = 0
    for line in toolchain.run("objdump", "-h", str(path)).splitlines():
        fields = line.split()
        if len(fields) >= 3 and fields[0].isdigit() and fields[1].startswith(".text"):
            total += int(fields[2], 16)
    return total


def compile_level(toolchain, level, workdir):
    objects = {}
    for source in SOURCES:
        output = workdir / (Path(source).stem + level + ".o")
        toolchain.run("g++", *TARGET_FLAGS, level, f"-I{ROOT}", "-c", str(ROOT / source), "-o", str(output))
        objects[source] = output
    return objects


def demangle_all(toolchain, names):
    names = sorted(names)
    if not names:
        return {}
    output = toolchain.run("c++filt", *names).splitlines()
    return dict(zip(names, output))


def short_name(demangled):
    """去掉 ctl:: 前缀、匿名命名空间、参数表和函数模板的返回类型，保留模板实参。"""
    name = demangled.replace("(anonymous namespace)::", "").replace("ctl::pid::", "").replace("ctl::", "")
    depth = 0
    start = 0
    for index, char in enumerate(name):
        if char == "<":
            depth += 1
        elif char == ">":
            depth -= 1
        elif char == " " and depth == 0:
            start = index + 1  # 函数模板的反修饰名以返回类型开头，例如 "void detail::prepare<...>"。
        elif char == "(" and depth == 0:
            return name[start:index]
    return name[start:]


def base_name(name):
    """去掉模板实参，用于按函数名匹配 detail::prepare、detail::step 等模板实例。"""
    depth = 0
    kept = []
    for char in name:
        if char == "<":
            depth += 1
        elif char == ">":
            depth -= 1
        elif depth == 0:
            kept.append(char)
    return "".join(kept)


def reachable(functions, entry):
    seen, stack, external = [], [entry], set()
    while stack:
        name = stack.pop()
        if name in seen:
            continue
        if name not in functions:
            external.add(name)
            continue
        seen.append(name)
        stack.extend(reversed(functions[name]["calls"]))
    return seen, external


def profile_level(toolchain, level, workdir):
    objects = compile_level(toolchain, level, workdir)
    functions = {}
    for path in objects.values():
        for name, function in parse_object(toolchain, path).items():
            functions.setdefault(name, function)  # 同名的内联/模板实例在链接时只留一份
    all_names = set(functions)
    for function in functions.values():
        all_names.update(function["calls"])
    demangled = demangle_all(toolchain, all_names)
    rows = []
    for label, prefix in ENTRIES:
        matches = [name for name in functions if demangled[name].startswith(prefix)]
        if len(matches) != 1:
            raise SystemExit(f"{level}: 入口 {prefix} 命中 {len(matches)} 个函数，需要恰好一个")
        seen, external = reachable(functions, matches[0])
        mnemonics = [m for name in seen for m in functions[name]["mnemonics"]]
        steady = [m for name in seen if base_name(short_name(demangled[name])) != PREPARE
                  for m in functions[name]["mnemonics"]]
        kernel = [name for name in seen if base_name(short_name(demangled[name])) == KERNEL]
        rows.append({
            "label": label,
            "functions": [short_name(demangled[name]) for name in seen],
            "bytes": sum(functions[name]["size"] for name in seen),
            "calls": sum(len(functions[name]["calls"]) for name in seen),
            "divisions": sum(m.startswith("vdiv") for m in mnemonics),
            "steady_divisions": sum(m.startswith("vdiv") for m in steady),
            "kernel_calls": sorted(short_name(demangled[c]) for name in kernel for c in functions[name]["calls"]),
            "fused": sum(m in FUSED for m in mnemonics),
            "external": sorted(short_name(demangled[name]) for name in external),
        })
    for row in rows:
        # 不变量：PID 自身的浮点政策下不得有隐式融合乘加，否则实现的舍入会随内联变化。
        if row["fused"]:
            raise SystemExit(f"{level}: {row['label']} 可达代码有 {row['fused']} 条融合乘加")
        # 不变量：M4F 没有双精度硬件，软件双精度调用说明表达式里混进了 double。
        soft_double = [name for name in row["external"] if name.startswith("__aeabi_d")]
        if soft_double:
            raise SystemExit(f"{level}: {row['label']} 调用软件双精度 {soft_double}")
        # 不变量：单拍内核不外调任何函数（小工具必须内联，见 common/force_inline.hpp）。
        if row["kernel_calls"]:
            raise SystemExit(f"{level}: {row['label']} 的 {KERNEL} 外调 {row['kernel_calls']}")
        if row["label"] in CACHED_ENTRIES:
            # 不变量：配置只在变化时校验，求解路径不调用校验。
            validation = [name for name in row["functions"] if name.startswith("check::validate")]
            if validation:
                raise SystemExit(f"{level}: {row['label']} 求解路径调用配置校验 {validation}")
            # 不变量：除法只在 dt 或配置变化时（{PREPARE}）出现。
            if row["steady_divisions"]:
                raise SystemExit(f"{level}: {row['label']} 稳态路径有 {row['steady_divisions']} 条除法")
    sizes = {source: text_bytes(toolchain, path) for source, path in objects.items()}
    return sizes, rows


def build(toolchain):
    with tempfile.TemporaryDirectory(prefix="pid_target_profile_") as tmp:
        results = {level: profile_level(toolchain, level, Path(tmp)) for level in OPT_LEVELS}
    lines = [
        f"工具链：`{toolchain.version()}`",
        "",
        f"公共选项：`{' '.join(TARGET_FLAGS)}`，不加 LTO。",
        "",
        "### 目标文件代码量",
        "",
        "单位是字节，统计 `.text*` 段（含字面量池）。",
        "",
        "| 翻译单元 | " + " | ".join(OPT_LEVELS) + " |",
        "|---|" + "---:|" * len(OPT_LEVELS),
    ]
    for source in SOURCES:
        lines.append(f"| `{source}` | " + " | ".join(str(results[level][0][source]) for level in OPT_LEVELS) + " |")
    for level in OPT_LEVELS:
        _, rows = results[level]
        lines += [
            "",
            f"### 入口可达代码（`{level}`）",
            "",
            "| 入口 | 可达函数 | 代码字节 | 静态调用点 | `vdiv` | 稳态 `vdiv` | 融合乘加 | 库外调用 |",
            "|---|---:|---:|---:|---:|---:|---:|---|",
        ]
        for row in rows:
            external = "、".join(f"`{name}`" for name in row["external"]) or "无"
            lines.append(f"| `{row['label']}` | {len(row['functions'])} | {row['bytes']} | {row['calls']} | "
                         f"{row['divisions']} | {row['steady_divisions']} | {row['fused']} | {external} |")
        lines += ["", "可达函数（深度优先，入口在前）："]
        for row in rows:
            lines.append(f"- `{row['label']}`：" + "、".join(f"`{name}`" for name in row["functions"]))
    return "\n".join(lines)


def recorded_toolchain(text):
    match = re.search(r"工具链：`([^`]+)`", text)
    return match.group(1) if match else None


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--write", action="store_true")
    mode.add_argument("--check", action="store_true")
    parser.add_argument("--prefix", default="arm-none-eabi-", help="交叉工具链前缀")
    args = parser.parse_args()

    toolchain = Toolchain(args.prefix)
    missing = toolchain.missing()
    if missing:
        print("无法验证 PID 目标平台画像：本机缺少 " + "、".join(missing))
        return UNVERIFIABLE if args.check else 1

    if not (args.write or args.check):
        print(build(toolchain))
        return 0

    text = DOC.read_text(encoding="utf-8")
    if text.count(BEGIN) != 1 or text.count(END) != 1:
        raise SystemExit(f"{DOC} 缺少唯一的生成区块标记")
    if args.check:
        recorded, local = recorded_toolchain(text), toolchain.version()
        if recorded != local:
            print(f"无法验证 PID 目标平台画像：文档记录的工具链是 {recorded}，本机是 {local}")
            return UNVERIFIABLE

    generated = build(toolchain)
    head, rest = text.split(BEGIN)
    _, tail = rest.split(END)
    updated = f"{head}{BEGIN}\n{generated}\n{END}{tail}"
    if args.check:
        if updated != text:
            print("PID 目标平台画像与重新编译结果不一致：确认代价变化后运行 "
                  "scripts/pid_target_profile.py --write，并在同一次改动里提交文档")
            return 1
        print("PID 目标平台画像一致")
        return 0
    DOC.write_text(updated, encoding="utf-8")
    print(f"已写入 {DOC.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
