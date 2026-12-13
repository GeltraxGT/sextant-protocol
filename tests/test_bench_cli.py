"""Slice B tests: SPEC, bench/bench.py, bin/sextant.

Must pass without the core (Slice A) -- refusal paths -- and with it.
"""
import json
import os
import stat
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(ROOT, "bin", "sextant")
BENCH = os.path.join(ROOT, "bench", "bench.py")
SPEC = os.path.join(ROOT, "SPEC.md")


def core_present():
    if ROOT not in sys.path:
        sys.path.insert(0, ROOT)
    try:
        import sextant.sim  # noqa: F401
        import sextant.core  # noqa: F401
    except Exception:
        return False
    return True


HAS_CORE = core_present()


def run(args):
    return subprocess.run(
        args, cwd=ROOT, capture_output=True, text=True, timeout=300
    )


class Spec(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(SPEC, encoding="utf-8") as fh:
            cls.text = fh.read()
        cls.lower = cls.text.lower()

    def test_spec_exists_and_not_ietf(self):
        self.assertIn("not an ietf", self.lower)
        self.assertIn("simulation", self.lower)

    def test_spec_covers_contract_topics(self):
        for needle in [
            "line of position",
            "least-squares",
            "error ellipse",
            "95%",
            "dead reckoning",
            "dilution of precision",
            "gps",
            "directory",
            "false landmark",
            "spoof",
            "survey error",
            "chart poisoning",
            "honest limits",
            "no fix",
        ]:
            self.assertIn(needle, self.lower, needle)


class CliUsage(unittest.TestCase):
    def test_bin_exists_and_executable(self):
        self.assertTrue(os.path.isfile(BIN))
        mode = os.stat(BIN).st_mode
        self.assertTrue(mode & stat.S_IXUSR, "bin/sextant must be executable")
        self.assertTrue(os.access(BIN, os.X_OK))

    def test_no_args_is_usage_exit_2(self):
        proc = run([sys.executable, BIN])
        self.assertEqual(proc.returncode, 2, proc.stderr)

    def test_unknown_command_is_usage_exit_2(self):
        proc = run([sys.executable, BIN, "frobnicate"])
        self.assertEqual(proc.returncode, 2, proc.stderr)

    def test_bad_option_is_usage_exit_2(self):
        proc = run([sys.executable, BIN, "sim", "--seeds", "banana"])
        self.assertEqual(proc.returncode, 2, proc.stderr)


@unittest.skipIf(HAS_CORE, "core present: refusal paths not applicable")
class WithoutCore(unittest.TestCase):
    def test_demo_refuses_exit_2(self):
        proc = run([sys.executable, BIN, "demo"])
        self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)

    def test_sim_refuses_exit_2(self):
        proc = run([sys.executable, BIN, "sim"])
        self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)

    def test_bench_cli_refuses_and_writes_nothing(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = os.path.join(tmp, "results.json")
            proc = run([sys.executable, BIN, "bench", "--out", out])
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            self.assertFalse(os.path.exists(out))

    def test_bench_script_refuses_and_writes_nothing(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = os.path.join(tmp, "results.json")
            proc = run([sys.executable, BENCH, "--out", out])
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            self.assertFalse(os.path.exists(out))


@unittest.skipUnless(HAS_CORE, "core absent: happy paths skipped")
class WithCore(unittest.TestCase):
    def test_demo_exit_0(self):
        proc = run([sys.executable, BIN, "demo"])
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("fix", proc.stdout.lower())
        self.assertIn("ellipse", proc.stdout.lower())

    def test_sim_exit_0_json(self):
        proc = run([sys.executable, BIN, "sim", "--seeds", "2"])
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        data = json.loads(proc.stdout)
        self.assertIsInstance(data, dict)
        self.assertTrue(data)

    def test_bench_script_writes_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = os.path.join(tmp, "results.json")
            proc = run([sys.executable, BENCH, "--seeds", "2", "--out", out])
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            with open(out, encoding="utf-8") as fh:
                data = json.load(fh)
            self.assertIsInstance(data, dict)
            self.assertTrue(data)

    def test_bench_cli_writes_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = os.path.join(tmp, "results.json")
            proc = run([sys.executable, BIN, "bench",
                        "--seeds", "2", "--out", out])
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            with open(out, encoding="utf-8") as fh:
                self.assertTrue(json.load(fh))


if __name__ == "__main__":
    unittest.main()
