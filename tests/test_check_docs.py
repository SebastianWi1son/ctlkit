"""文档门禁的正反例：每条规则都要能在最小夹具上变红。"""

import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "check_docs.py"
SPEC = importlib.util.spec_from_file_location("check_docs", SCRIPT)
docs = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(docs)

# 独立列出 README「文档」一节登记的文档；不从被测门禁的清单生成夹具。
ENTRIES = (
    "README.md", "AGENTS.md", "CHANGELOG.md", "oracle/README.md",
    "docs/public/README.md", "docs/public/anti_windup.md", "docs/shared/OPEN_GAPS.md",
    "docs/public/spec/README.md", "docs/public/spec/pid.md", "docs/public/spec/lpf.md",
    "docs/public/spec/ramp.md", "docs/public/spec/smooth_planner.md",
    "docs/public/spec/deadzone.md", "docs/public/spec/trapezoid.md",
)


class DocsGateTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        for entry in ENTRIES:
            self.write(entry, "文档。\n")
        self.write("README.md", "\n".join(f"[文档]({entry})" for entry in ENTRIES) + "\n")

    def write(self, rel, content):
        path = self.root / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8")

    def link_from_readme(self, rel):
        readme = self.root / "README.md"
        readme.write_text(readme.read_text(encoding="utf-8") + f"[新文档]({rel})\n", encoding="utf-8")

    def errors(self, include_task_material=False):
        inventory = {
            p.relative_to(self.root).as_posix()
            for p in self.root.rglob("*") if p.is_file()
            and (include_task_material or not p.relative_to(self.root).as_posix().startswith("docs/agent/"))
        }
        paths, _ = docs.collect(self.root)
        with patch.object(docs, "tracked_files", return_value=inventory), \
                patch.object(docs, "is_external", return_value=False):
            return docs.check(paths, self.root)

    def rules(self, **kwargs):
        return {(rule, rel) for rule, rel, _ in self.errors(**kwargs)}

    def test_complete_set_passes(self):
        self.assertEqual(self.errors(), [])

    def test_missing_required_doc_fails(self):
        for entry in ENTRIES:
            with self.subTest(entry=entry):
                path = self.root / entry
                original = path.read_text(encoding="utf-8")
                path.unlink()
                self.assertIn(("R1", entry), self.rules())
                path.write_text(original, encoding="utf-8")

    def test_tracked_task_material_fails(self):
        self.write("docs/agent/draft.md", "临时草稿。\n")
        self.assertIn(("R2", "docs/agent/draft.md"), self.rules(include_task_material=True))

    def test_ignored_task_material_is_not_checked(self):
        self.write("docs/agent/draft.md", "草稿：`missing/file.hpp:12` [坏链接](missing.md)\n")
        paths, _ = docs.collect(self.root)
        self.assertNotIn(self.root / "docs/agent/draft.md", paths)
        self.assertEqual(self.errors(), [])

    def test_doc_cannot_depend_on_task_material(self):
        self.write("docs/agent/draft.md", "草稿。\n")
        self.write("docs/public/spec/pid.md", "[依据](../../agent/draft.md)\n")
        self.assertIn(("R2", "docs/public/spec/pid.md"), self.rules())
        self.write("docs/public/spec/pid.md", "依据：`docs/agent/draft.md`\n")
        self.assertIn(("R2", "docs/public/spec/pid.md"), self.rules())

    def test_line_reference_fails(self):
        for text in ("见 `pid/core/pid.cpp:25`。\n", "见 pid.cpp:25-51。\n", "见第 68 行。\n"):
            with self.subTest(text=text):
                self.write("docs/public/spec/pid.md", text)
                self.assertIn(("R3", "docs/public/spec/pid.md"), self.rules())

    def test_changelog_is_exempt_from_history_checks(self):
        self.write("CHANGELOG.md", "旧路径 `docs/roadmap.md` 曾在 roadmap.md:12。\n")
        self.assertEqual(self.errors(), [])

    def test_broken_link_fails(self):
        self.write("docs/public/spec/pid.md", "[依据](missing.md)\n")
        self.assertIn(("R4", "docs/public/spec/pid.md"), self.rules())

    def test_missing_repository_path_fails(self):
        self.write("docs/public/README.md", "实现文件 `pid/core/missing.cpp`。\n")
        self.assertIn(("R5", "docs/public/README.md"), self.rules())

    def test_missing_path_in_layout_block_fails(self):
        self.write("docs/public/README.md", "```text\n├── missing_file.hpp\n```\n")
        self.assertIn(("R5", "docs/public/README.md"), self.rules())

    def test_code_member_access_is_not_a_path(self):
        self.write("docs/public/README.md", "```cpp\nconst float x = abc_ac.c + 1;\n    abc_ac.c + center };\n```\n")
        self.assertEqual(self.errors(), [])

    def test_ignored_external_path_passes(self):
        self.write("docs/public/README.md", "快照 `docs/research/reference/vendor.cpp`。\n")
        inventory = {p.relative_to(self.root).as_posix() for p in self.root.rglob("*") if p.is_file()}
        paths, _ = docs.collect(self.root)
        with patch.object(docs, "tracked_files", return_value=inventory), \
                patch.object(docs, "is_external", return_value=True):
            self.assertEqual(docs.check(paths, self.root), [])

    def test_orphan_doc_fails_until_linked(self):
        self.write("docs/shared/notes.md", "没人链接的文档。\n")
        self.assertIn(("R6", "docs/shared/notes.md"), self.rules())
        self.link_from_readme("docs/shared/notes.md")
        self.assertEqual(self.errors(), [])

    def test_user_notes_are_not_checked(self):
        notes = ("docs/user/README.md", "docs/user/nested/draft.md")
        for note in notes:
            self.write(note, "用户草稿：`missing/file.hpp:12` [笔记](missing.md)\n")
        paths, _ = docs.collect(self.root)
        for note in notes:
            self.assertNotIn(self.root / note, paths)
        self.assertEqual(self.errors(), [])

    def test_user_named_paths_outside_user_directory_are_checked(self):
        self.write("docs/user_notes/README.md", "[坏链接](missing.md)\n")
        self.link_from_readme("docs/user_notes/README.md")
        self.assertIn(("R4", "docs/user_notes/README.md"), self.rules())

    def test_link_to_missing_user_note_fails(self):
        self.write("docs/shared/OPEN_GAPS.md", "[用户入口](../user/README.md)\n")
        self.assertIn(("R4", "docs/shared/OPEN_GAPS.md"), self.rules())


if __name__ == "__main__":
    unittest.main()
