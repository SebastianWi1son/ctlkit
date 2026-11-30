#!/usr/bin/env python3
"""downstream_diff.py —— 校验下游仓库里的 ctlkit 副本与上游逐字一致。

用法：
    python3 scripts/downstream_diff.py <下游仓库路径>                 # 自动探测布局
    python3 scripts/downstream_diff.py <下游仓库路径> --vendor third_party/ctlkit
    python3 scripts/downstream_diff.py <下游仓库路径> --selftest       # 跑工具自测（不碰下游）
    python3 scripts/downstream_diff.py <下游仓库路径> --lib <上游路径>

两种下游布局（接入与升级方法见 docs/public/README.md）：

  ① **vendor 整目录（推荐）**：`<下游>/third_party/ctlkit/{pid,signal,planning,common} 和 version.hpp` 逐字拷上游。
     比对**只在该目录**内按相对路径逐个文件进行；下游其它地方的**同名文件**必须二选一：
       · 删掉（不再需要）；或
       · 改成「转发头」——文件里带标记行 `// ctlkit-forwarder`，且确实 `#include "pid/…" 等模块头`。
       未标记的同名文件一律判失败（防止「旧副本留在原地各改各的」再次分叉）。

  ② **散拷贝**（旧布局）：旧上游文件名唯一时，全树按文件名逐一比对（允许来源戳行）；组件目录中的同名文件要求 vendor 相对路径。

判据：
  · 上游每个文件在下游都能找到；
  · 逐行一致，只允许差异在「来源戳行」（形如 `// from ctlkit vX.Y.Z`）；
  · 转发头必须带标记行 + 至少一条 `#include "pid/…" 等模块头`。
退出码：0 = 通过；1 = 有缺失 / 差异 / 不合格的转发头 / 未标记的同名文件。
"""

import argparse
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

MODULES = ("pid", "signal", "planning", "common")
STAMP = re.compile(r"^\s*//\s*from ctlkit\b")
FORWARDER = re.compile(r"^\s*//.*ctlkit-forwarder")
# 转发头必须包含新的模块公开头或版本头。
CTL_INCLUDE = re.compile(r'^\s*#\s*include\s+[<"](?:(?:pid|signal|planning|common)/[^">]+|version\.hpp)[">]')
SKIP_DIRS = {".git", "build", "cmake-build-debug", "cmake-build-release", "__pycache__", ".idea"}
VENDOR_CANDIDATES = ("third_party/ctlkit", "vendor/ctlkit", "third_party/ctl-kit")


def norm_lines(path: pathlib.Path):
    """规范化内容：去行尾空白、丢掉来源戳行。"""
    text = path.read_text(encoding="utf-8", errors="replace")
    return [ln.rstrip() for ln in text.splitlines() if not STAMP.match(ln)]


def is_skipped_dir(name: str) -> bool:
    """构建目录与以 . 开头的目录（版本库、编辑器、同步快照）不是源码，两侧都不比对。"""
    return name in SKIP_DIRS or name.startswith(("build-", "cmake-build", "."))


def git_tracked(lib: pathlib.Path):
    """lib 是 git 工作树根时返回已跟踪文件的相对路径集合，否则 None。"""
    try:
        top = subprocess.run(["git", "-C", str(lib), "rev-parse", "--show-toplevel"],
                             capture_output=True, text=True, check=True).stdout.strip()
        if pathlib.Path(top).resolve() != lib.resolve():
            return None
        out = subprocess.run(["git", "-c", "core.quotePath=false", "-C", str(lib), "ls-files", "-z",
                              "--", "version.hpp", *MODULES],
                             capture_output=True, text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        return None
    return {p for p in out.split("\0") if p}


def library_files(lib: pathlib.Path):
    """上游的模块头/实现与版本头，即 `git archive` 导出的那一份。

    lib 是 git 工作树根时只取已跟踪文件（本地构建目录、草稿不算上游）；
    否则（干净导出、自测夹具）扫盘并跳过构建目录。
    """
    tracked = git_tracked(lib)
    rels = [lib / "version.hpp"] if (lib / "version.hpp").is_file() else []
    for module in MODULES:
        for path in sorted((lib / module).rglob("*")):
            if path.suffix not in (".hpp", ".cpp") or not path.is_file():
                continue
            if any(is_skipped_dir(part) for part in path.relative_to(lib).parts[:-1]):
                continue
            rels.append(path)
    files = {p.relative_to(lib).as_posix(): p for p in rels}
    if tracked is not None:
        files = {rel: p for rel, p in files.items() if rel in tracked}
    return files


def upstream_problem(lib: pathlib.Path):
    """上游目录不可用时返回原因，可用时返回 None。不绑定具体头文件路径，布局调整后仍然成立。"""
    files = library_files(lib)
    if "version.hpp" not in files:
        return f"❌ 上游路径不对（找不到已跟踪的 version.hpp）：{lib}"
    empty = [m for m in MODULES if not any(rel.startswith(m + "/") for rel in files)]
    if empty:
        return f"❌ 上游路径不对（模块 {'、'.join(empty)} 下没有头文件或实现）：{lib}"
    return None


def is_forwarder(path: pathlib.Path):
    """返回 (是否带标记, 是否真转发)。"""
    try:
        lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return (False, False)
    marked = any(FORWARDER.match(ln) for ln in lines)
    real = any(CTL_INCLUDE.match(ln) for ln in lines)
    return (marked, real)


def iter_files(root: pathlib.Path):
    for p in root.rglob("*"):
        if not p.is_file():
            continue
        if any(is_skipped_dir(part) for part in p.relative_to(root).parts[:-1]):
            continue
        yield p


def detect_vendor(target: pathlib.Path, explicit: str):
    if explicit:
        v = (target / explicit).resolve()
        return v if v.is_dir() else None
    for cand in VENDOR_CANDIDATES:
        v = target / cand
        if v.is_dir():
            return v
    return None


def compare(target: pathlib.Path, lib: pathlib.Path, vendor_rel: str, quiet: bool = False):
    """返回 (退出码, 输出行列表)。"""
    libs = library_files(lib)
    vendor = detect_vendor(target, vendor_rel)
    out = []
    bad, missing, ok, forwarders = [], [], [], []

    if vendor is not None:
        # ── 布局①：只比 vendor 目录；下游其它位置不许再留同名文件（除非转发头）──
        names = {pathlib.Path(rel).name for rel in libs}
        for rel, src in libs.items():
            dst = vendor / rel
            if not dst.is_file():
                missing.append(rel)
            elif norm_lines(dst) == norm_lines(src) and dst.read_text(encoding="utf-8") == src.read_text(encoding="utf-8"):
                ok.append(dst.relative_to(target).as_posix())
            elif norm_lines(dst) == norm_lines(src):
                ok.append(dst.relative_to(target).as_posix() + "  （仅来源戳行不同）")
            else:
                bad.append((rel, dst.relative_to(target).as_posix()))
        for p in iter_files(target):
            if p.name not in names:
                continue
            relp = p.relative_to(target).as_posix()
            if vendor in p.parents:
                continue
            marked, real = is_forwarder(p)
            if marked and real:
                forwarders.append(relp)
            elif marked and not real:
                bad.append((p.name, relp + "  ← 标了转发头却没 #include \"pid/…\" 等模块头"))
            elif norm_lines(p) == norm_lines(lib / next(r for r in libs if pathlib.Path(r).name == p.name)):
                bad.append((p.name, relp + "  ← 旧副本仍在（要么删掉，要么改成转发头）"))
            else:
                bad.append((p.name, relp + "  ← 与上游同名但内容不同，且未标 `// ctlkit-forwarder`"))
        scope_desc = f"vendor 目录 {vendor.relative_to(target).as_posix()}"
    else:
        # ── 布局②：全树按文件名比对（旧散拷贝）──
        names = [pathlib.Path(rel).name for rel in libs]
        if len(names) != len(set(names)):
            return 1, [
                f"❌ 下游未找到 vendor 目录（已探测 {'、'.join(VENDOR_CANDIDATES)}），且上游有同名文件，无法按散拷贝比对。",
                "   · vendor 副本在别处：用 --vendor <相对路径> 指定；",
                "   · 下游通过 add_subdirectory、FetchContent 或子模块直接使用上游源码：本工具不适用，改为核对所固定的 SHA。",
            ]
        hits = {name: [] for name in names}
        for p in iter_files(target):
            if p.name in hits:
                hits[p.name].append(p)
        for rel, src in libs.items():
            name = pathlib.Path(rel).name
            found = hits[name]
            if not found:
                missing.append(name)
                continue
            for dst in found:
                marked, real = is_forwarder(dst)
                if marked and real:
                    forwarders.append(dst.relative_to(target).as_posix())
                elif norm_lines(dst) == norm_lines(src):
                    ok.append(dst.relative_to(target).as_posix())
                else:
                    bad.append((name, dst.relative_to(target).as_posix()))
        scope_desc = "全树（散拷贝）"

    if not quiet:
        out.append(f"上游 {lib}")
        out.append(f"下游 {target}   上游文件 {len(libs)} 个 · 比对范围：{scope_desc}\n")
        for rel in ok:
            out.append(f"  ✅ identical  {rel}")
        for rel in forwarders:
            out.append(f"  ↪  forwarder  {rel}")
        for rel, where in bad:
            out.append(f"  ❌ differs    {where}")
        for rel in missing:
            out.append(f"  ⚠️  缺失       {rel}")
        out.append("")
        if bad or missing:
            out.append(f"❌ 不通过：差异 {len(bad)} 处 · 缺失 {len(missing)} 个")
        else:
            out.append(f"✅ 全部一致（副本 {len(ok)} 处 · 转发头 {len(forwarders)} 处）")
    return (1 if (bad or missing) else 0), out


def selftest() -> int:
    """工具自测：改坏必红。用临时目录造四种下游形态。"""
    lib = pathlib.Path(__file__).resolve().parent.parent
    fails = 0

    def case(name, mutate, expect_rc, vendor_rel="", reference=None):
        nonlocal fails
        with tempfile.TemporaryDirectory() as td:
            down = pathlib.Path(td) / "down"
            vend = down / "third_party" / "ctlkit"
            vend.mkdir(parents=True)
            source = reference or lib
            for rel, path in library_files(source).items():
                destination = vend / rel
                destination.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(path, destination)
            legacy = down / "inc" / "foc" / "algo"
            legacy.mkdir(parents=True, exist_ok=True)
            (legacy / "pid_solver.hpp").write_text(
                '// ctlkit-forwarder —— 转发到上游\n#pragma once\n#include "pid/solver/pid_solver.hpp"\n', encoding="utf-8")
            mutate(down, vend, legacy)
            rc, lines = compare(down, source, vendor_rel, quiet=True)
            if rc == expect_rc:
                print(f"  ✅ {name}（退出码 {rc} 符合预期）")
            else:
                print(f"  ❌ {name}：期望退出码 {expect_rc}，实际 {rc}")
                print("\n".join("      " + ln for ln in lines))
                fails += 1

    print("downstream_diff.py 自测：")
    case("① 干净的 vendor + 转发头 → 通过", lambda d, v, l: None, 0)
    case("② vendor 里改一行 → 变红",
         lambda d, v, l: (v / "pid/solver/pid_solver.cpp").write_text(
             (v / "pid/solver/pid_solver.cpp").read_text(encoding="utf-8").replace("integral_", "integral_ ", 1), encoding="utf-8"), 1)
    case("③ vendor 缺一个文件 → 变红",
         lambda d, v, l: (v / "signal" / "ramp" / "core" / "ramp.hpp").unlink(), 1)
    case("④ 转发头去掉标记（旧副本嫌疑）→ 变红",
         lambda d, v, l: (l / "pid_solver.hpp").write_text(
             '#pragma once\n#include "pid/solver/pid_solver.hpp"\n', encoding="utf-8"), 1)
    case("⑤ 标了转发头却没包含模块头 → 变红",
         lambda d, v, l: (l / "pid_solver.hpp").write_text(
             '// ctlkit-forwarder\n#pragma once\n', encoding="utf-8"), 1)
    case("⑥ 组件实现缺失 → 变红",
         lambda d, v, l: (v / "planning/smooth_planner/core/smooth_planner.hpp").unlink(), 1)
    case("⑦ 组件检查被改 → 变红",
         lambda d, v, l: (v / "signal/lpf/solver/check/step.hpp").write_text(
             "// modified check\n", encoding="utf-8"), 1)
    case("⑧ 库级谓词缺失 → 变红",
         lambda d, v, l: (v / "common/numeric_predicates.hpp").unlink(), 1)
    case("⑨ 模块谓词缺失 → 变红",
         lambda d, v, l: (v / "planning/shared/numeric_predicates.hpp").unlink(), 1)
    case("⑩ 组件散拷贝归属不明 → 变红",
         lambda d, v, l: shutil.rmtree(v), 1)
    with tempfile.TemporaryDirectory() as td:
        old = pathlib.Path(td)
        (old / "signal/src").mkdir(parents=True)
        (old / "signal/src/ramp.cpp").write_text("// unique legacy implementation\n", encoding="utf-8")
        (old / "version.hpp").write_text("#pragma once\n", encoding="utf-8")
        def scatter(down, vend, legacy):
            shutil.rmtree(vend)
            flat = down / "legacy"
            flat.mkdir()
            for src in library_files(old).values():
                shutil.copy2(src, flat / src.name)
        case("⑪ 旧上游文件名唯一的散拷贝 → 通过", scatter, 0, reference=old)
        case("⑫ 旧散拷贝改一行 → 变红",
             lambda d, v, l: (scatter(d, v, l), (d / "legacy/ramp.cpp").write_text(
                 "// modified legacy implementation\n", encoding="utf-8")), 1, reference=old)

    def expect(name, ok, detail=""):
        nonlocal fails
        print(f"  {'✅' if ok else '❌'} {name}" + ("" if ok else f"：{detail}"))
        fails += 0 if ok else 1

    base = library_files(lib)
    junk = ("signal/cmake-build-debug/CMakeFiles/CompilerIdCXX/CMakeCXXCompilerId.cpp",
            "planning/build-g431/CMakeFiles/CompilerIdCXX/CMakeCXXCompilerId.cpp",
            "pid/build/generated.hpp", "pid/.cache/draft.hpp")
    with tempfile.TemporaryDirectory() as td:
        copy = pathlib.Path(td) / "export"
        for rel, path in base.items():
            (copy / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, copy / rel)
        for rel in junk:
            (copy / rel).parent.mkdir(parents=True, exist_ok=True)
            (copy / rel).write_text("// build output\n", encoding="utf-8")
        got = set(library_files(copy))
        expect("⑬ 非 git 上游：构建目录与 . 目录不算上游文件", got == set(base),
               f"多出 {sorted(got - set(base))}，缺少 {sorted(set(base) - got)}")

        git = ["git", "-C", str(copy), "-c", "user.name=selftest", "-c", "user.email=selftest@invalid"]
        subprocess.run([*git, "init", "-q"], check=True)
        subprocess.run([*git, "add", "--", *base], check=True)
        subprocess.run([*git, "commit", "-q", "-m", "fixture"], check=True)
        (copy / "pid/scratch.hpp").write_text("// untracked draft\n", encoding="utf-8")
        got = set(library_files(copy))
        expect("⑭ git 上游：只取已跟踪文件（未跟踪草稿与构建目录不算）", got == set(base),
               f"多出 {sorted(got - set(base))}，缺少 {sorted(set(base) - got)}")

    expect("⑮ 当前仓库布局被认作合法上游", upstream_problem(lib) is None, str(upstream_problem(lib)))
    with tempfile.TemporaryDirectory() as td:
        bare = pathlib.Path(td)
        (bare / "version.hpp").write_text("#pragma once\n", encoding="utf-8")
        expect("⑯ 只有 version.hpp 的目录被拒为上游", upstream_problem(bare) is not None)
        for module in MODULES:
            (bare / module).mkdir()
            (bare / module / "x.hpp").write_text("#pragma once\n", encoding="utf-8")
        (bare / "version.hpp").unlink()
        expect("⑰ 缺 version.hpp 的目录被拒为上游", upstream_problem(bare) is not None)

    case("⑱ 下游 . 目录里的旧快照不参与同名检查 → 通过",
         lambda d, v, l: ((d / ".stversions").mkdir(), (d / ".stversions/pid_solver.cpp").write_text(
             "// stale snapshot\n", encoding="utf-8")), 0)
    with tempfile.TemporaryDirectory() as td:
        down = pathlib.Path(td)
        (down / "src").mkdir()
        rc, lines = compare(down, lib, "", quiet=True)
        expect("⑲ 无 vendor 的下游：失败并说明直接引用上游时改核对 SHA",
               rc == 1 and any("本工具不适用" in ln for ln in lines), f"rc={rc} {lines}")
    print("自测通过 ✅" if fails == 0 else f"自测失败 ❌（{fails} 例）")
    return 0 if fails == 0 else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="校验下游 ctlkit 副本与上游一致（vendor 目录 / 转发头 / 来源戳）")
    ap.add_argument("target", nargs="?", help="下游仓库路径（--selftest 时可省略）")
    ap.add_argument("--lib", default=str(pathlib.Path(__file__).resolve().parent.parent),
                    help="上游 ctlkit 路径（默认本脚本所在仓库）")
    ap.add_argument("--vendor", default="", help="下游里 vendor 目录的相对路径（默认自动探测 third_party/ctlkit）")
    ap.add_argument("--selftest", action="store_true", help="跑工具自测（不接触真实下游）")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    lib = pathlib.Path(args.lib).resolve()
    target = pathlib.Path(args.target or ".").resolve()
    problem = upstream_problem(lib)
    if problem:
        sys.exit(problem)
    if not target.is_dir():
        sys.exit(f"❌ 下游路径不存在：{target}")

    rc, lines = compare(target, lib, args.vendor)
    print("\n".join(lines))
    return rc


if __name__ == "__main__":
    sys.exit(main())
