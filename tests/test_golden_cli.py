"""黄金读取器的黑盒校验：输入借已提交 CSV，坏文件必须明确失败。"""

import argparse
from pathlib import Path
import subprocess
import tempfile
import unittest

PARSER = argparse.ArgumentParser()
PARSER.add_argument("executable")
ARGS, UNITTEST_ARGS = PARSER.parse_known_args()
EXECUTABLE = str(Path(ARGS.executable).resolve())
ROOT = Path(__file__).resolve().parents[1]
GOLDEN = ROOT / "tests/golden"


class GoldenCLITest(unittest.TestCase):
    def test_trapezoid_boundary_rejects_invalid_budget_or_inputs(self):
        text = (GOLDEN / "trapezoid_boundary_n10_pos.csv").read_text()
        header = next(line for line in text.splitlines() if line.startswith("# params:"))
        values = dict(token.split("=") for token in header.split(":", 1)[1].split())
        for key, value in (("max_rate", "0"), ("max_accel", "-1"), ("start_rate", "3")):
            params = {**values, key: value}
            self.assert_rejected(text.replace(header, "# params: " + " ".join(k + "=" + v for k, v in params.items())))
        lines = text.splitlines()
        index = next(i for i, line in enumerate(lines) if not line.startswith("#"))
        for column in (0, 4, 5, 6, 7, 8, 9):
            changed = list(lines)
            row = changed[index].split()
            row[column] = "-1"
            changed[index] = " ".join(row)
            self.assert_rejected("\n".join(changed))

    def test_trapezoid_core_rejects_invalid_inputs_and_timings(self):
        text = (GOLDEN / "trapezoid_crossing.csv").read_text()
        header = next(line for line in text.splitlines() if line.startswith("# params:"))
        values = dict(token.split("=") for token in header.split(":", 1)[1].split())
        for key in values:
            params = {k: v for k, v in values.items() if k != key}
            self.assert_rejected(text.replace(header, "# params: " + " ".join(k + "=" + v for k, v in params.items())))
        for key, value in (("max_rate", "0"), ("max_accel", "-1"), ("start_rate", "3"),
                           ("t_accel", "-1"), ("t_cruise", "-1"), ("t_brake", "-1")):
            params = {**values, key: value}
            self.assert_rejected(text.replace(header, "# params: " + " ".join(k + "=" + v for k, v in params.items())))
        headers = "\n".join(line for line in text.splitlines() if line.startswith("#"))
        self.assert_rejected(headers + "\n-1 0 0 0\n")

    def test_kinematic_math_rejects_invalid_operations_and_denominators(self):
        text = (GOLDEN / "trapezoid_math.csv").read_text()
        headers = "\n".join(line for line in text.splitlines() if line.startswith("#"))
        for row in ("6 1 2 3 0", "0.5 1 2 3 0", "4 1 0 0 0",
                    "2 1 2 0 0", "5 1 2 0 0"):
            with self.subTest(row=row):
                self.assert_rejected(headers + "\n" + row + "\n")

    def run_fixture(self, text):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "fixture.csv"
            path.write_text(text, encoding="utf-8")
            return subprocess.run([EXECUTABLE, str(path)], capture_output=True, text=True)

    def assert_rejected(self, text):
        run = self.run_fixture(text)
        self.assertEqual(run.returncode, 2, run.stdout + run.stderr)
        self.assertIn("FAIL", run.stdout)

    def test_committed_vectors_still_pass(self):
        paths = sorted(str(path) for path in GOLDEN.glob("*.csv"))
        self.assertTrue(paths)
        run = subprocess.run([EXECUTABLE, *paths], capture_output=True, text=True)
        self.assertEqual(run.returncode, 0, run.stdout + run.stderr)

    def test_retune_parameters_fail_loudly(self):
        text = (GOLDEN / "pid_cache_retune.csv").read_text()
        header = next(line for line in text.splitlines() if line.startswith("# params:"))
        values = dict(token.split("=") for token in header.split(":", 1)[1].split())
        rows = sum(1 for line in text.splitlines() if line and not line.startswith("#"))
        def changed(updates=(), missing=None):
            params = dict(values)
            params.update(updates)
            if missing is not None:
                del params[missing]
            return text.replace(header, "# params: " + " ".join(k + "=" + v for k, v in params.items()))
        for key in ("retune_step", "retune_kp", "retune_ki", "retune_kd"):
            self.assert_rejected(changed(missing=key))
        for step in ("0", "-1", "1.5", str(rows)):
            self.assert_rejected(changed({"retune_step": step}))

    def test_interval_parameters_fail_loudly(self):
        text = (GOLDEN / "pid_range_clamp.csv").read_text()
        header = next(line for line in text.splitlines() if line.startswith("# params:"))
        values = dict(token.split("=") for token in header.split(":", 1)[1].split())
        def changed(updates=(), missing=None):
            params = dict(values)
            params.update(updates)
            if missing is not None:
                del params[missing]
            return text.replace(header, "# params: " + " ".join(k + "=" + v for k, v in params.items()))
        for prefix in ("out", "i"):
            for suffix in ("_enabled", "_lower", "_upper"):
                self.assert_rejected(changed(missing=prefix + suffix))
            for value in ("-1", "0.5", "2"):
                self.assert_rejected(changed({prefix + "_enabled": value}))
            for bounds in (("1", "2"), ("-2", "-1"), ("2", "-2")):
                self.assert_rejected(changed({prefix + "_enabled": "1",
                                             prefix + "_lower": bounds[0], prefix + "_upper": bounds[1]}))
            self.assert_rejected(changed({prefix + "_lower": "nan"}))

    def test_empty_and_comment_only_files_fail(self):
        for text in ("", "# comment\n", "# case: empty\n# component: pid\n# tol: 0\n"):
            with self.subTest(text=text):
                self.assert_rejected(text)
        text = (GOLDEN / "lpf_step.csv").read_text()
        self.assert_rejected("\n".join(line for line in text.splitlines() if line.startswith("#")))

    def test_missing_or_duplicate_metadata_fail(self):
        lines = (GOLDEN / "lpf_step.csv").read_text().splitlines()
        for key in ("case", "component", "params", "tol", "columns"):
            with self.subTest(key=key):
                self.assert_rejected("\n".join(line for line in lines if not line.startswith(f"# {key}:")))
                header = next(line for line in lines if line.startswith(f"# {key}:"))
                self.assert_rejected(header + "\n" + "\n".join(lines))

    def test_numeric_junk_and_nonfinite_values_fail(self):
        lines = (GOLDEN / "lpf_step.csv").read_text().splitlines()
        index = next(i for i, line in enumerate(lines) if not line.startswith("#"))
        for token in ("junk", "nan", "inf", "1e999", "1e-999", "1e40", "1e-60"):
            for column in range(3):
                with self.subTest(token=token, column=column):
                    changed = list(lines)
                    row = changed[index].split()
                    row[column] = token
                    changed[index] = " ".join(row)
                    self.assert_rejected("\n".join(changed))
        changed = list(lines)
        changed[index] += " trailing_junk"
        self.assert_rejected("\n".join(changed))

    def test_truncated_or_extra_columns_fail(self):
        lines = (GOLDEN / "lpf_step.csv").read_text().splitlines()
        index = next(i for i, line in enumerate(lines) if not line.startswith("#"))
        for row in (" ".join(lines[index].split()[:-1]), lines[index] + " 0"):
            changed = list(lines)
            changed[index] = row
            self.assert_rejected("\n".join(changed))

    def test_bad_tolerance_and_parameters_fail(self):
        text = (GOLDEN / "lpf_step.csv").read_text()
        tol = next(line for line in text.splitlines() if line.startswith("# tol:"))
        params = next(line for line in text.splitlines() if line.startswith("# params:"))
        for value in ("-1", "nan", "inf", "1e999", "0 trailing", ""):
            with self.subTest(value=value):
                self.assert_rejected(text.replace(tol, "# tol: " + value))
        for value in ("", "Tf=nan", "Tf=0.01junk", "Tf", "Tf=0.01 Tf=0.02", "typo=0.01"):
            with self.subTest(value=value):
                self.assert_rejected(text.replace(params, "# params: " + value))

    def test_flag_columns_are_boolean(self):
        lines = (GOLDEN / "pid_flags_sat.csv").read_text().splitlines()
        index = next(i for i, line in enumerate(lines) if not line.startswith("#"))
        for col in (4, 5):
            changed = list(lines)
            row = changed[index].split()
            row[col] = "2"
            changed[index] = " ".join(row)
            self.assert_rejected("\n".join(changed))

    def test_initialization_requires_complete_seed(self):
        text = (GOLDEN / "pid_init_filter.csv").read_text()
        params = next(line for line in text.splitlines() if line.startswith("# params:"))
        tokens = params.split()
        for key in ("initial_error_prev", "initial_measure_prev", "initial_integral",
                    "initial_d_filter_output", "initial_output"):
            with self.subTest(missing=key):
                reduced = " ".join(token for token in tokens if not token.startswith(key + "="))
                self.assert_rejected(text.replace(params, reduced))

    def test_conditional_flags_and_switch_are_boolean(self):
        lines = (GOLDEN / "pid_ci_external.csv").read_text().splitlines()
        index = next(i for i, line in enumerate(lines) if not line.startswith("#"))
        for col in (4, 5, 6, 12, 13, 14, 15, 16):
            with self.subTest(column=col):
                changed = list(lines)
                row = changed[index].split()
                row[col] = "2"
                changed[index] = " ".join(row)
                self.assert_rejected("\n".join(changed))
        text = "\n".join(lines)
        for value in ("-1", "0.5", "2"):
            with self.subTest(switch=value):
                self.assert_rejected(text.replace("conditional_integration=1.0",
                                                 "conditional_integration=" + value))

    def test_feedforward_format_and_flags(self):
        lines = (GOLDEN / "pid_ff_dynamic.csv").read_text().splitlines()
        index = next(i for i, line in enumerate(lines) if not line.startswith("#"))
        for col in (4, 5, 6, 14, 15, 16, 17, 18):
            with self.subTest(column=col):
                changed = list(lines)
                row = changed[index].split()
                row[col] = "2"
                changed[index] = " ".join(row)
                self.assert_rejected("\n".join(changed))
        for col in (7, 13):
            changed = list(lines)
            row = changed[index].split()
            row[col] = "nan"
            changed[index] = " ".join(row)
            self.assert_rejected("\n".join(changed))
        for row in (" ".join(lines[index].split()[:-1]), lines[index] + " 0"):
            changed = list(lines)
            changed[index] = row
            self.assert_rejected("\n".join(changed))

    def test_feedforward_initialization_requires_complete_seed(self):
        text = (GOLDEN / "pid_ff_filter_init.csv").read_text()
        params = next(line for line in text.splitlines() if line.startswith("# params:"))
        for key in ("initial_error_prev", "initial_measure_prev", "initial_integral",
                    "initial_d_filter_output", "initial_output"):
            with self.subTest(missing=key):
                reduced = " ".join(token for token in params.split() if not token.startswith(key + "="))
                self.assert_rejected(text.replace(params, reduced))


if __name__ == "__main__":
    unittest.main(argv=[__file__, *UNITTEST_ARGS])
