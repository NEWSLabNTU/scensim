"""The test subprocesses of this suite (subtest.run) run under unittest: no pytest, no plugins
(issue 288).

scripts/isaac_lane.sh runs this suite under unittest in Isaac's Python. A subprocess that ran
`python -m pytest` there failed two ways: where pytest is installed, it autoloaded
launch_testing's pytest11 entry point (isaacsim.ros2.core's rclpy), which imports lark, and
exited 3 where lark is absent (newslab-server118); where it is not installed, there was no
pytest to run (newslab-server243). Here a directory with a pytest that fails at import and a
pytest11 plugin that fails at import stands in for both: subprocesses run by subtest.run pass
on it."""
import os
import re
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import subtest  # noqa: E402

# the modules that run a subprocess of tests; each goes through subtest
SPAWNERS = ("test_follow_trajectory_torch.py", "test_lanelet_distance_torch.py",
            "test_no_host_reads.py")


def _hostile(root):
    """On `root`: a pytest that fails at import, a pytest11 entry point that fails at import,
    and a test module: a class of two passing tests and a skipped one, a class whose test
    fails."""
    (root / "pytest").mkdir()
    (root / "pytest" / "__init__.py").write_text("raise ImportError('no pytest here')\n")
    (root / "broken_plugin.py").write_text("import a_module_that_is_not_here\n")
    info = root / "broken_plugin-0.0.dist-info"
    info.mkdir()
    (info / "METADATA").write_text("Metadata-Version: 2.1\nName: broken-plugin\nVersion: 0.0\n")
    (info / "entry_points.txt").write_text("[pytest11]\nbroken = broken_plugin\n")
    (root / "mod_one.py").write_text(textwrap.dedent("""\
        import os
        import unittest


        class One(unittest.TestCase):
            def test_pytest_is_not_importable(self):
                with self.assertRaises(ImportError):
                    import pytest  # noqa: F401

            def test_the_extra_variable_arrives(self):
                self.assertEqual(os.environ.get("SUBTEST_FLAG"), "on")

            def test_skipped(self):
                self.skipTest("a reason")


        class Fails(unittest.TestCase):
            def test_fails(self):
                self.fail("as it should")
        """))


class TheSubprocessRunsUnderUnittest(unittest.TestCase):
    def test_the_argv_is_unittests(self):
        self.assertEqual(subtest.argv(["m.C", "m.D"]),
                         [sys.executable, "-m", "unittest", "-v", "m.C", "m.D"])

    def test_the_env_is_this_ones_plus_the_extras(self):
        env = subtest.env(SOME_FLAG="1")
        self.assertEqual(env["SOME_FLAG"], "1")
        self.assertEqual(env["PATH"], os.environ["PATH"])

    def test_it_runs_where_pytest_does_not_import(self):
        with tempfile.TemporaryDirectory() as d:
            _hostile(Path(d))
            path = os.pathsep.join(filter(None, [d, os.environ.get("PYTHONPATH")]))
            r = subtest.run(["mod_one.One"], cwd=d, timeout=300, PYTHONPATH=path,
                            SUBTEST_FLAG="on")
            self.assertEqual(r.returncode, 0, r.output)
            self.assertTrue(r.ok, r.output)
            self.assertEqual((r.ran, r.skipped, r.passed), (3, 1, 2), r.output)

    def test_it_imports_what_this_process_imports(self):
        """The suite's modules put src/scensim and src/scensim_sampler on sys.path when they
        load, which under `unittest discover` holds for the whole process and not for a child:
        the child gets this process's sys.path entries (those outside the interpreter's own
        prefixes) on PYTHONPATH."""
        with tempfile.TemporaryDirectory() as d, tempfile.TemporaryDirectory() as lib:
            _hostile(Path(d))
            (Path(lib) / "only_on_sys_path.py").write_text("VALUE = 7\n")
            (Path(d) / "mod_two.py").write_text(textwrap.dedent("""\
                import unittest


                class Two(unittest.TestCase):
                    def test_it_imports(self):
                        import only_on_sys_path
                        self.assertEqual(only_on_sys_path.VALUE, 7)
                """))
            sys.path.insert(0, lib)
            try:
                self.assertIn(lib, subtest.env()["PYTHONPATH"].split(os.pathsep))
                r = subtest.run(["mod_two.Two"], cwd=d, timeout=300)
            finally:
                sys.path.remove(lib)
            self.assertTrue(r.ok, r.output)
            self.assertEqual(r.passed, 1, r.output)

    def test_isaacs_python_is_an_interpreter_under_isaac_root(self):
        self.assertFalse(subtest.in_isaacs_python({}))
        self.assertTrue(subtest.in_isaacs_python({"ISAAC_ROOT": sys.prefix}))
        self.assertFalse(subtest.in_isaacs_python({"ISAAC_ROOT": "/nonexistent/isaac"}))


class TheGlibcProbe(unittest.TestCase):
    """The bit-for-bit runs need torch's default-capability math to be glibc's: in Isaac's
    Python a measured mismatch skips them with the numbers; anywhere else it does not, so the
    run fails there (issue 288)."""

    def test_it_measures_this_torch(self):
        try:
            import torch  # noqa: F401
        except ImportError:
            self.skipTest("torch is not importable here")
        m = subtest.glibc_mismatch(n=2000)
        self.assertEqual(set(m["differ"]), {"cos", "sin", "atan2", "hypot"})
        self.assertEqual(m["n"], 2000)
        self.assertTrue(m["torch"])

    def test_a_mismatch_skips_only_in_isaacs_python(self):
        bad = {"torch": "9.9", "n": 100, "differ": {"cos": 3, "sin": 0, "atan2": 0, "hypot": 0}}
        good = dict(bad, differ={"cos": 0, "sin": 0, "atan2": 0, "hypot": 0})
        with self.assertRaises(unittest.SkipTest) as cm:
            subtest.skip_unless_glibc_exact(self, probe=lambda: bad, isaac=True)
        self.assertIn("torch 9.9", str(cm.exception))
        self.assertIn("cos differs from glibc's in 3 of 100", str(cm.exception))
        # the system lane: no skip, the bit-for-bit run goes ahead and fails on its own
        subtest.skip_unless_glibc_exact(self, probe=lambda: bad, isaac=False)
        subtest.skip_unless_glibc_exact(self, probe=lambda: good, isaac=True)

    def test_the_bit_for_bit_spawners_ask_it(self):
        for name in ("test_follow_trajectory_torch.py", "test_lanelet_distance_torch.py"):
            self.assertTrue("subtest.skip_unless_glibc_exact(" in (HERE / name).read_text(), name)


class AFailureAndTheSpawners(unittest.TestCase):
    def test_a_failure_is_not_ok(self):
        with tempfile.TemporaryDirectory() as d:
            _hostile(Path(d))
            r = subtest.run(["mod_one.Fails"], cwd=d, timeout=300, PYTHONPATH=d)
            self.assertNotEqual(r.returncode, 0, r.output)
            self.assertFalse(r.ok, r.output)
            self.assertEqual(r.ran, 1, r.output)

    def test_every_spawner_goes_through_it(self):
        for name in SPAWNERS:
            src = (HERE / name).read_text()
            self.assertTrue("subtest.run(" in src, name)
            self.assertIsNone(re.search(r'"-m",\s*"pytest"', src), name)
            self.assertFalse("import subprocess" in src, name)


if __name__ == "__main__":
    unittest.main()
