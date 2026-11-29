#!/usr/bin/env python3
"""
check_docs.py — 文档门禁：只查机器判得了的几条，语义由人审阅。

用法：
    scripts/check_docs.py          # 检查；有违规 → 退出码 1
    scripts/check_docs.py --list   # 列出受查文档
    scripts/check_docs.py --why    # 打印规则清单

设计：
  · 零依赖，CI 无需 pip install。
  · 「存在」以 git 跟踪 + 未忽略的新文件为准：本地有、但被忽略的目录（如 docs/research/reference/）
    不能冒充可交付文件，否则会本地过、CI 挂。
  · CHANGELOG 是只增不改的历史记录，里面的旧路径和行号是当时的快照，免查 R3/R5。
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# 不受查：用户笔记、Agent 临时施工区、忽略的第三方快照与构建产物。
SKIP_PREFIXES = (Path("docs/user"), Path("docs/agent"))
SKIP_DIRS = {"reference", "build", "node_modules", ".git", ".venv"}
TASK_DIR = Path("docs/agent")

# 必须存在且已跟踪的文档。
REQUIRED = (
    "README.md", "AGENTS.md", "CHANGELOG.md", "oracle/README.md",
    "docs/public/README.md", "docs/public/anti_windup.md", "docs/shared/OPEN_GAPS.md",
    "docs/public/spec/README.md", "docs/public/spec/pid.md", "docs/public/spec/lpf.md",
    "docs/public/spec/ramp.md", "docs/public/spec/smooth_planner.md",
    "docs/public/spec/deadzone.md", "docs/public/spec/trapezoid.md",
)
# 入口文档不要求被别处链接。
ROOTS = {"README.md", "AGENTS.md", "CHANGELOG.md"}
# 历史记录：免查行号与路径存在性。
HISTORY = {"CHANGELOG.md"}

SRC_EXT = r"(?:cpp|hpp|hh|h|cc|c|py|md|txt|cmake|yml|yaml|json|sh)"
LINE_RES = (re.compile(rf"[\w./-]+\.{SRC_EXT}\s*:\s*\d+(?:\s*-\s*\d+)?"),  # foo.cpp:25 / foo.hpp:25-51
            re.compile(r"第\s*\d+\s*行"))
MD_LINK = re.compile(r"\[[^\]]*\]\(\s*<?([^)>\s]+)>?(?:\s+\"[^\"]*\")?\s*\)")
BACKTICK = re.compile(r"`([^`\n]+)`")
PATHY = re.compile(rf"^[\w.-]+(?:/[\w.-]+)+\.{SRC_EXT}$")
FENCE = re.compile(r"^\s*(?:```|~~~)")
BARE_ANY = re.compile(rf"[\w./-]+\.{SRC_EXT}\b")
TREE_CHARS = "├└│─┌┐┘┴┬┤"
CODE_PUNCT = ";{}(),=+"
EXTERNAL = ("http://", "https://", "mailto:", "#", "data:")


def is_under(rel: Path, prefixes) -> bool:
    return any(rel == pre or pre in rel.parents for pre in prefixes)


def tracked_files(root: Path):
    """git 跟踪的文件 + 未被忽略的新文件（相对路径集合）。"""
    try:
        out = subprocess.run(
            ["git", "-c", "core.quotePath=false", "-C", str(root),
             "ls-files", "-z", "-co", "--exclude-standard"],
            capture_output=True, text=True, check=True).stdout
        return {p for p in out.split("\0") if p}
    except Exception:  # 非 git 环境 → 退回扫盘
        return {p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file()}


_IGNORE_CACHE = {}


def is_external(root: Path, tok: str) -> bool:
    """路径落在 .gitignore 下 → 指向本地外部材料，不是在声称仓库里有。"""
    if tok not in _IGNORE_CACHE:
        try:
            r = subprocess.run(["git", "-C", str(root), "check-ignore", "-q", tok], capture_output=True)
            _IGNORE_CACHE[tok] = r.returncode == 0
        except Exception:
            _IGNORE_CACHE[tok] = False
    return _IGNORE_CACHE[tok]


def collect(root: Path):
    """返回 (受查文档列表, 跳过数)。"""
    managed, skipped = [], 0
    for p in sorted(root.rglob("*.md")):
        rel = p.relative_to(root)
        if (any(part in SKIP_DIRS or part.startswith(".") for part in rel.parts)
                or is_under(rel, SKIP_PREFIXES)):
            skipped += 1
            continue
        managed.append(p)
    return managed, skipped


def split_fences(text: str):
    """返回 (代码块外的正文, 代码块内的内容)。"""
    outside, inside, buf, is_in = [], [], [], False
    for ln in text.splitlines():
        if FENCE.match(ln):
            (inside if is_in else outside).extend(buf)
            buf, is_in = [], not is_in
            continue
        buf.append(ln)
    (inside if is_in else outside).extend(buf)
    return "\n".join(outside), "\n".join(inside)


def path_tokens(text: str):
    """反引号里带目录的仓库路径（如 `pid/core/pid.cpp`）。"""
    for m in BACKTICK.finditer(text):
        tok = m.group(1).strip()
        if "*" in tok or " " in tok or tok.startswith(("http", "-", "~", "/")):
            continue
        if PATHY.match(tok):
            yield tok


def _is_layout_line(ln: str, m) -> bool:
    """代码块里这一行是在列文件（目录树/清单），还是在贴代码（成员访问 `abc.c` 之类）。"""
    if any(c in ln for c in TREE_CHARS) or ln.lstrip()[:1] in "-*#|":
        return True
    head = ln[:m.start()].rstrip()
    if head and not all(c in TREE_CHARS for c in head.lstrip()):
        return False
    return not any(c in ln[m.end():] for c in CODE_PUNCT)


def layout_names(fenced: str):
    for ln in fenced.splitlines():
        for m in BARE_ANY.finditer(ln.split("//", 1)[0]):
            if _is_layout_line(ln, m):
                yield m.group(0)


def local_links(body: str):
    for m in MD_LINK.finditer(body):
        target = m.group(1).strip()
        if target.startswith(EXTERNAL):
            continue
        target = target.split("#", 1)[0]
        if target:
            yield target


def check(paths, root):
    """返回 [(规则, 相对路径, 说明)]。"""
    errors = []
    tracked = tracked_files(root)
    basenames = {Path(t).name for t in tracked}
    rels = {p: p.relative_to(root).as_posix() for p in paths}
    texts = {p: p.read_text(encoding="utf-8", errors="replace") for p in paths}

    for entry in REQUIRED:
        if entry not in tracked or not (root / entry).is_file():
            errors.append(("R1", entry, "缺少必需文档（必须存在且已跟踪）"))

    for entry in sorted(tracked):
        if is_under(Path(entry), (TASK_DIR,)):
            errors.append(("R2", entry, "docs/agent/ 临时材料不得入库"))

    linked = set()
    for p in paths:
        rel, text = rels[p], texts[p]
        body, fenced = split_fences(text)
        history = rel in HISTORY

        if not history:
            for pat in LINE_RES:
                for m in pat.finditer(body):
                    errors.append(("R3", rel, f"出现行号引用 `{m.group(0)}`"))

        for target in local_links(body):
            dest = p.parent / target
            if not dest.exists():
                errors.append(("R4", rel, f"链接指向不存在的路径：`{target}`"))
                continue
            try:
                dest_rel = dest.resolve().relative_to(root.resolve())
            except ValueError:
                continue
            linked.add(dest_rel.as_posix())
            if is_under(dest_rel, (TASK_DIR,)):
                errors.append(("R2", rel, f"正式文档依赖 docs/agent/ 临时材料：`{target}`"))

        for tok in path_tokens(body):
            if is_under(Path(tok), (TASK_DIR,)):
                errors.append(("R2", rel, f"正式文档依赖 docs/agent/ 临时材料：`{tok}`"))

        if not history:
            cands = set(path_tokens(body)) | set(layout_names(fenced))
            for tok in sorted(cands):
                if tok in tracked or Path(tok).name in basenames:
                    continue
                if (p.parent.relative_to(root) / tok).as_posix() in tracked:
                    continue
                if is_external(root, tok):
                    continue
                errors.append(("R5", rel, f"引用了不存在的文件：`{tok}`"))

    for p in paths:
        rel = rels[p]
        if rel not in ROOTS and rel not in linked:
            errors.append(("R6", rel, "没有任何文档链接到它：并入现有文档，或在 README「文档」中登记"))

    return errors


WHY = """\
  R1  必需文档必须存在且已被 git 跟踪
  R2  docs/agent/ 临时材料不入库，正式文档不链接它
  R3  正文禁止「文件:行号」与「第 N 行」（CHANGELOG 免查）
  R4  markdown 本地链接的目标必须存在
  R5  反引号或代码块目录树里的仓库路径必须存在（CHANGELOG 免查；被 .gitignore 的外部路径放行）
  R6  除 README / AGENTS / CHANGELOG 外，每份文档都要被别的文档链接到

不受查：docs/user/（用户笔记）· docs/agent/ · reference/ · build/ · 以 . 开头的目录
"""


def main():
    ap = argparse.ArgumentParser(description="文档门禁")
    ap.add_argument("--list", action="store_true", help="列出受查文档")
    ap.add_argument("--why", action="store_true", help="打印规则清单")
    args = ap.parse_args()
    if args.why:
        print(WHY)
        return 0

    paths, skipped = collect(ROOT)
    if args.list:
        for p in paths:
            print(p.relative_to(ROOT).as_posix())
        return 0

    errors = check(paths, ROOT)
    print(f"文档门禁：受查 {len(paths)} 个 md（跳过 {skipped} 个）")
    for rule, path, msg in errors:
        print(f"❌ {rule}  {path}\n      {msg}")
    if errors:
        print(f"\n❌ {len(errors)} 处违规 —— 门禁不通过")
        return 1
    print("✅ 全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
