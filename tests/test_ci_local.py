"""本地 CI 的失败/未验证语义；不需要安装 YAML，因为不测试 YAML 解析。"""

import contextlib
import importlib.util
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch


spec = importlib.util.spec_from_file_location(
    "ci_local", Path(__file__).resolve().parents[1] / "scripts/ci_local.py")
ci = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {"yaml": Mock()}):
    spec.loader.exec_module(ci)


class LocalCITest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)

    def run_main(self, script=None, extra=(), uses=None):
        step = {"uses": uses} if uses else {"run": script}
        workflow = {"jobs": {"probe": {"steps": [step]}}}

        def workspace(tag, clean, root):
            dst = root / tag
            dst.mkdir()
            return dst

        output = io.StringIO()
        with patch.object(ci, "load_workflow", return_value=workflow), \
                patch.object(ci, "make_workspace", side_effect=workspace), \
                patch.object(sys, "argv", ["ci_local.py", *extra]), \
                contextlib.redirect_stdout(output):
            rc = ci.main()
        return rc, output.getvalue()

    def test_missing_command_is_incomplete(self):
        rc, out = self.run_main("ctlkit_missing_command_20261003")
        self.assertNotEqual(rc, 0)
        self.assertIn("未完整验证", out)
        self.assertNotIn("全部通过", out)

    def test_allow_skips_still_reports_incomplete(self):
        rc, out = self.run_main("ctlkit_missing_command_20261003", ("--allow-skips",))
        self.assertEqual(rc, 0)
        self.assertIn("未完整验证", out)
        self.assertNotIn("全部通过", out)

    def test_script_failure_remains_failure_even_with_allow_skips(self):
        rc, _ = self.run_main("exit 1", ("--allow-skips",))
        self.assertNotEqual(rc, 0)

    def test_successful_script_text_does_not_masquerade_as_missing_tool(self):
        rc, out = self.run_main("echo 'command not found'")
        self.assertEqual(rc, 0)
        self.assertIn("全部通过", out)

    def test_unknown_action_is_incomplete(self):
        rc, out = self.run_main(uses="example/custom-action@v1")
        self.assertNotEqual(rc, 0)
        self.assertIn("未完整验证", out)

    def test_platform_checkout_is_expected_setup(self):
        rc, _ = self.run_main(uses="actions/checkout@v4")
        self.assertEqual(rc, 0)

    def test_unknown_job_is_readable_usage_error(self):
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr), self.assertRaises(SystemExit) as error:
            self.run_main("true", ("--job", "absent"))
        self.assertNotEqual(error.exception.code, 0)
        self.assertIn("没有这个 job", stderr.getvalue())
        self.assertNotIn("Traceback", stderr.getvalue())

    def test_dependent_steps_stop_on_failure_or_missing_tool(self):
        for script in ("exit 1", "ctlkit_missing_command_20261003"):
            with self.subTest(script=script):
                workflow = {"steps": [{"run": script}, {"run": "touch should_not_run"}]}

                def workspace(tag, clean, root):
                    return root

                with patch.object(ci, "make_workspace", side_effect=workspace), \
                        contextlib.redirect_stdout(io.StringIO()):
                    ci.run_job("probe", workflow, self.root, False, False)
                self.assertFalse((self.root / "should_not_run").exists())

    def test_local_only_jobs_join_workflow(self):
        with patch.object(ci.yaml, "safe_load", return_value={"jobs": {"probe": {"steps": []}}}):
            jobs = ci.load_workflow()["jobs"]
        self.assertIn("probe", jobs)
        steps = jobs["target-profile"]["steps"]
        self.assertIn("scripts/pid_target_profile.py --check", steps[0]["run"])

    def test_local_only_job_must_not_shadow_workflow_job(self):
        workflow = {"jobs": {"target-profile": {"steps": []}}}
        with patch.object(ci.yaml, "safe_load", return_value=workflow), \
                self.assertRaises(SystemExit) as error:
            ci.load_workflow()
        self.assertIn("重名", str(error.exception.code))

    def test_unverifiable_exit_code_is_incomplete_not_pass(self):
        rc, out = self.run_main("exit 127")
        self.assertNotEqual(rc, 0)
        self.assertIn("未完整验证", out)
        self.assertNotIn("全部通过", out)


if __name__ == "__main__":
    unittest.main()
