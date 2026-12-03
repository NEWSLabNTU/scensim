"""CI's queue lane runs `just test` in parallel jobs, each `just test only:=<groups>
[shard:=<i>/<n>]` (.github/workflows/ci.yml). The lanes stay in the recipe; these tests keep the
jobs and the recipe's groups from diverging: every group runs in exactly one job, a sharded
group in every shard of its count, and the jobs beside the build only groups that need no
colcon install."""
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent


def recipe_list(name):
    """A bash array of the test recipe: `name=(a b c)`."""
    m = re.search(rf"^    {name}=\(([^)]*)\)$", (ROOT / "justfile").read_text(), re.M)
    assert m, f"no {name}=(...) in the test recipe"
    return m.group(1).split()


def gated_groups():
    """The groups the recipe's lanes are gated on (`if want <group>; then`)."""
    return re.findall(r"^    if want ([a-z-]+); then$", (ROOT / "justfile").read_text(), re.M)


def jobs():
    wf = yaml.safe_load((ROOT / ".github/workflows/ci.yml").read_text())["jobs"]
    out = {}
    for name in ("queue-build", "queue-rust", "queue-pure", "queue-test"):
        job = wf[name]
        if "strategy" in job:
            m = job["strategy"]["matrix"]
            cells = m.get("include") or [{"only": o} for o in m["only"]]
        else:
            run = "\n".join(s.get("run", "") for s in job["steps"])
            cells = [{"only": o} for o in re.findall(r"^\s*just test only:=(\S+)$", run, re.M)]
        out[name] = [(c["only"].split(","), c.get("shard")) for c in cells]
    return out


def test_every_group_gates_lanes_and_every_gate_is_a_group():
    assert sorted(gated_groups()) == sorted(recipe_list("groups"))
    assert len(set(gated_groups())) == len(gated_groups())
    assert set(recipe_list("pure")) <= set(recipe_list("groups"))


def test_the_queue_jobs_run_every_group_once():
    runs = {}
    for cells in jobs().values():
        for groups, shard in cells:
            for g in groups:
                runs.setdefault(g, []).append(shard)
    assert sorted(runs) == sorted(recipe_list("groups"))
    for g, shards in runs.items():
        if shards == [None]:
            continue
        n = {int(s.split("/")[1]) for s in shards}
        assert len(n) == 1 and None not in shards, (g, shards)
        assert sorted(int(s.split("/")[0]) for s in shards) == list(range(1, n.pop() + 1)), (g, shards)


def test_only_scensim_is_sharded():
    for cells in jobs().values():
        for groups, shard in cells:
            assert shard is None or groups == ["scensim"], (groups, shard)


def test_the_build_job_runs_no_tests():
    """The test jobs wait for the whole build job: a lane in it would delay them all."""
    assert jobs()["queue-build"] == []


def test_the_jobs_beside_the_build_need_no_install():
    for groups, _ in jobs()["queue-pure"]:
        assert set(groups) <= set(recipe_list("pure")), groups


def test_a_docs_only_queue_entry_skips_the_build_and_test_jobs():
    """Issue 272: the image job classifies a merge_group entry (scripts/ci_docs_only.py, the
    queue ref against its base) and every queue job is skipped when it changed only documents;
    `CI` takes a skipped job as passed."""
    wf = yaml.safe_load((ROOT / ".github/workflows/ci.yml").read_text())["jobs"]
    assert "docs_only" in wf["image"]["outputs"]
    run = "\n".join(s.get("run", "") for s in wf["image"]["steps"])
    assert "scripts/ci_docs_only.py" in run and "merge_group.base_sha" in yaml.safe_dump(wf["image"])
    assert "scripts/check_docs.py" in run   # a docs-only entry still has its documents checked
    for name in ("queue-build", "queue-rust", "queue-pure", "queue-test"):
        assert "image" in wf[name]["needs"], name
        assert "needs.image.outputs.docs_only != 'true'" in wf[name]["if"], name
