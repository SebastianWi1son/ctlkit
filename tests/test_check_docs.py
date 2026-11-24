"""阅读路由门禁的负例：缺入口、坏链接、临时/历史材料泄漏必须失败。"""

import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "check_docs.py"
SPEC = importlib.util.spec_from_file_location("check_docs", SCRIPT)
docs = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(docs)
HEADER = "---\nclass: fact\ngenerated: false\n---\n"
# 独立按阅读路由建立夹具；不能从被测门禁的入口清单生成测试输入。
ENTRIES = (
    "README.md", "AGENTS.md", "docs/README.md",
    "docs/public/README.md", "docs/shared/README.md",
    "docs/shared/OPEN_GAPS.md",
    "oracle/README.md", "docs/public/spec/README.md", "docs/public/spec/pid.md",
    "docs/public/spec/lpf.md", "docs/public/spec/ramp.md", "docs/public/spec/smooth_planner.md",
    "docs/public/spec/deadzone.md", "docs/public/spec/trapezoid.md",
)


class ReadingRouteGateTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        for entry in ENTRIES:
            self.write(entry, HEADER + "事实入口。\n")
        links = "\n".join(f"[入口]({entry})" for entry in ENTRIES)
        self.write("README.md", HEADER + links)
        self.write("AGENTS.md", HEADER + "[产品入口](README.md)\n")

    def write(self, rel, content):
        path = self.root / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8")

    def errors(self, include_task_material=False):
        inventory = {
            p.relative_to(self.root).as_posix()
            for p in self.root.rglob("*") if p.is_file()
            and (include_task_material or not p.relative_to(self.root).as_posix().startswith("docs/agent/"))
        }
        paths, _ = docs.collect(self.root)
        with patch.object(docs, "tracked_files", return_value=inventory):
            errors, _ = docs.check(paths, self.root)
        return errors

    def test_complete_route_passes(self):
        self.assertFalse(self.errors())

    def test_missing_required_entry_fails(self):
        for entry in ENTRIES:
            with self.subTest(entry=entry):
                path = self.root / entry
                original = path.read_text(encoding="utf-8")
                path.unlink()
                self.assertTrue(any(rule == "R7" and rel == entry
                                    for rule, rel, _ in self.errors()))
                path.write_text(original, encoding="utf-8")

    def test_ignored_task_material_is_not_loaded(self):
        self.write("docs/agent/draft.md", "没有元数据的临时草稿。\n")
        paths, _ = docs.collect(self.root)
        self.assertNotIn(self.root / "docs/agent/draft.md", paths)
        self.assertFalse(self.errors())

    def test_deliverable_task_material_fails(self):
        self.write("docs/agent/draft.md", "临时草稿。\n")
        self.assertTrue(any(rule == "R8" and rel == "docs/agent/draft.md"
                            for rule, rel, _ in self.errors(include_task_material=True)))

    def test_contract_cannot_link_isolated_material(self):
        for target in ("docs/agent/draft.md", "trash/docs-legacy-2026-10-03/draft.md",
                       "legacy/draft.md"):
            with self.subTest(target=target):
                self.write(target, "旧材料。\n")
                # 从组件契约到仓库根的相对链接，必须在目标存在时仍失败。
                self.write("docs/public/spec/pid.md", HEADER + f"[依据](../../../{target})\n")
                self.assertTrue(any(rule == "R8" and rel == "docs/public/spec/pid.md"
                                    for rule, rel, _ in self.errors()))

    def test_entry_cannot_reference_task_file_as_code(self):
        self.write("README.md", (self.root / "README.md").read_text(encoding="utf-8")
                   + "\n依据：`docs/agent/draft.md`\n")
        with patch.object(docs, "is_external", return_value=True):
            self.assertTrue(any(rule == "R8" and rel == "README.md"
                                for rule, rel, _ in self.errors()))

    def test_existing_broken_link_gate_still_fails(self):
        self.write("docs/public/spec/pid.md", HEADER + "[依据](missing.md)\n")
        self.assertTrue(any(rule == "R4" for rule, _, _ in self.errors()))

    def test_old_root_entry_cannot_coexist(self):
        self.write("docs/TODO.md", HEADER + "旧的开放问题入口。\n")
        self.assertTrue(any(rule == "R9" and rel == "docs/TODO.md"
                            for rule, rel, _ in self.errors()))

    def test_work_material_cannot_live_in_shared(self):
        self.write("docs/shared/draft.md",
                   "---\nclass: work\ngenerated: false\naccepted: false\n---\n草稿。\n")
        self.assertTrue(any(rule == "R9" and rel == "docs/shared/draft.md"
                            for rule, rel, _ in self.errors()))

    def test_authority_cannot_depend_on_user_note(self):
        self.write("docs/user/understanding.md", HEADER + "用户理解。\n")
        for entry, target in (("docs/public/spec/pid.md", "../../user/understanding.md"),
                              ("docs/shared/OPEN_GAPS.md", "../user/understanding.md")):
            with self.subTest(entry=entry):
                self.write(entry, HEADER + f"[依据]({target})\n")
                self.assertTrue(any(rule == "R8" and rel == entry
                                    for rule, rel, _ in self.errors()))

    def test_user_router_can_navigate_notes(self):
        self.write("docs/user/understanding.md", HEADER + "用户理解。\n")
        self.write("docs/user/README.md", HEADER + "[笔记](understanding.md)\n")
        self.assertFalse(self.errors())

    def test_user_documents_are_not_loaded(self):
        # No metadata, broken references and line numbers are all user-owned.
        invalid = "用户草稿：`missing/file.hpp:12` [笔记](missing.md)\n"
        notes = ("docs/user/README.md", "docs/user/understanding.md",
                 "docs/user/nested/draft.md")
        for note in notes:
            self.write(note, invalid)
        paths, _ = docs.collect(self.root)
        for note in notes:
            self.assertNotIn(self.root / note, paths)
        self.assertFalse(self.errors())

    def test_user_entry_is_optional(self):
        self.assertFalse((self.root / "docs/user/README.md").exists())
        self.assertFalse(self.errors())

    def test_user_named_paths_outside_user_directory_remain_managed(self):
        for rel in ("docs/public/user/guide.md", "docs/shared/user_notes.md",
                    "docs/user_notes/README.md"):
            with self.subTest(rel=rel):
                self.write(rel, "没有文件头的正式文档。\n")
                paths, _ = docs.collect(self.root)
                self.assertIn(self.root / rel, paths)
                self.assertTrue(any(rule == "R1" and path == rel
                                    for rule, path, _ in self.errors()))

    def test_formal_link_to_missing_user_entry_still_fails(self):
        self.write("docs/shared/README.md", HEADER + "[用户入口](../user/README.md)\n")
        self.assertTrue(any(rule == "R4" and rel == "docs/shared/README.md"
                            for rule, rel, _ in self.errors()))


if __name__ == "__main__":
    unittest.main()
