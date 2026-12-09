"""scensim #131: the drift task takes its project's directory as `project_dir`, a required field
(`env.project_dir=<dir>` to train_rl.py), with no default path into a user project: the
MuSHR drift project left scensim for NEWSLabNTU/2026-scensim-offroad. The same shape as
leadbrake's (#134, 241): `project(project_dir)` names the directory, refusing an empty one by
name and one without the start distribution, naming the file; the config resolves it once given,
and the env's start resolves it again, refusing an empty one. Its tests read the fixture under
test/data/mushr_drift/."""
import tempfile
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
FIXTURE = HERE / "data" / "mushr_drift"

try:
    from scensim_batch.tasks import drift as D
except ImportError:      # no torch or no Isaac Lab
    D = None


def cfg(**kw):
    """The fields resolve() reads, as the trainer's arguments leave them."""
    c = SimpleNamespace(project_dir="", starts="stock", starts_log="", pool_seed=-1,
                        drift_component="", vesc_params="component/mushr_vesc.yaml",
                        state_source="vio",
                        events=SimpleNamespace(randomize_gains=None))
    for k, v in kw.items():
        setattr(c, k, v)
    return c


@unittest.skipIf(D is None, "no torch or no Isaac Lab")
class ProjectDir(unittest.TestCase):
    def test_no_project_dir_is_refused_by_name(self):
        with self.assertRaisesRegex(ValueError, r"project_dir is required: pass "
                                                r"env\.project_dir=<the project's directory> "
                                                r"to train_rl\.py"):
            D.project("")
        with self.assertRaisesRegex(ValueError, r"project_dir is required"):
            D.MushrDriftRLEnvCfg.resolve(cfg())

    def test_a_directory_without_the_distribution_is_refused_naming_it(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(ValueError, r"scenarios/mushr_drift_dist\.xosc"):
                D.project(d)

    def test_the_given_directory_is_returned(self):
        self.assertEqual(D.project(str(FIXTURE)), FIXTURE)

    def test_the_field_is_declared_empty(self):
        import dataclasses   # configclass: every default is a factory, so ask an instance
        self.assertIn("project_dir", {f.name for f in dataclasses.fields(D.MushrDriftRLEnvCfg)})
        self.assertEqual(D.MushrDriftRLEnvCfg().project_dir, "")

    def test_the_default_config_is_made_and_refused_only_at_the_envs_start(self):
        """The trainer makes the default config and sets its fields after (hydra), so making
        it does not ask for project_dir; DriftEnv's start resolves it again, and refuses."""
        c = D.MushrDriftRLEnvCfg()
        self.assertEqual(c.project_dir, "")
        with self.assertRaisesRegex(ValueError, r"project_dir is required"):
            c.resolve()
        c.project_dir = str(FIXTURE)
        c.resolve()
        self.assertEqual(c.start_pool["distribution"],
                         str(FIXTURE / "scenarios" / "mushr_drift_dist.xosc"))

    def test_the_project_dir_is_the_one_used(self):
        c = cfg(project_dir=str(FIXTURE))
        D.MushrDriftRLEnvCfg.resolve(c)
        self.assertEqual(c.start_pool["distribution"],
                         str(FIXTURE / "scenarios" / "mushr_drift_dist.xosc"))
        c = cfg(project_dir=str(FIXTURE), starts="uniform")
        D.MushrDriftRLEnvCfg.resolve(c)
        self.assertEqual(c.start_pool["distribution"],
                         str(FIXTURE / "scenarios" / "mushr_drift_uniform_dist.xosc"))

    def test_row_as_vesc_parameters_are_the_projects(self):
        c = cfg(project_dir=str(FIXTURE), drift_component="row_a")
        D.MushrDriftRLEnvCfg.resolve(c)
        doc = yaml.safe_load((FIXTURE / "component" / "mushr_vesc.yaml").read_text())
        self.assertEqual(c.component_params, doc["params"])
        self.assertEqual(c.vesc_driver, doc["driver"])

    def test_no_path_into_a_user_project_is_left(self):
        self.assertFalse(hasattr(D, "_project"))
        src = Path(D.__file__).read_text()
        self.assertNotIn("scenarios\" / \"projects", src)



@unittest.skipIf(D is None, "no torch or no Isaac Lab")
class TheStateSource(unittest.TestCase):
    """Issue 226: the drift task observes the car through its D435i (vio) by default, with no
    mark, in any project; its true state (truth_debug) resolves only in a project whose settings
    say purpose: debug, and its cfg names the mark."""

    def evaluation_project(self, d):
        import shutil
        shutil.copytree(FIXTURE / "scenarios", Path(d) / "scenarios")
        return d

    def test_vio_is_the_default_with_no_mark(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            c = cfg(project_dir=self.evaluation_project(d))
            D.MushrDriftRLEnvCfg.resolve(c)
            self.assertEqual((c.state_source, c.debug), ("vio", []))

    def test_truth_in_a_debug_project_resolves_with_its_mark(self):
        c = cfg(project_dir=str(FIXTURE), state_source="truth_debug")
        D.MushrDriftRLEnvCfg.resolve(c)
        self.assertEqual(c.debug, ["ego_state_truth_debug"])

    def test_truth_in_an_evaluation_project_is_refused_naming_the_issue(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            c = cfg(project_dir=self.evaluation_project(d), state_source="truth_debug")
            with self.assertRaisesRegex(ValueError, r"purpose: debug.*#226"):
                D.MushrDriftRLEnvCfg.resolve(c)

if __name__ == "__main__":
    unittest.main()
