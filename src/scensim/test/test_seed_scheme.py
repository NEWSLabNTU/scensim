"""#48: a repetition's seed. Under `plus-k` (every run before #48) run k of a suite with base
seed S got S + k, so two suites whose base seeds differ by less than their repetition count
shared runs. `seedseq-v1` (the default since the user's ruling, 2026-12-04) keeps run 0 at S
and gives run k >= 1 numpy's SeedSequence(S, spawn_key=(k,)) word, masked to 31 bits; scensim
computes it without numpy, and these tests hold it to numpy's."""
import json

import pytest
import yaml

from scensim import results, run
from scensim import seed_scheme as ss


def test_the_schemes_and_the_default():
    assert ss.SCHEMES == ("plus-k", "seedseq-v1") and ss.DEFAULT == "seedseq-v1"


@pytest.mark.parametrize("base", [0, 1, 10, 11, 1000, 2**31 - 1, 2**40 + 7])
def test_seedseq_v1_is_numpys_seedsequence_word(base):
    np = pytest.importorskip("numpy")
    for k in range(1, 8):
        want = int(np.random.SeedSequence(base, spawn_key=(k,)).generate_state(1, np.uint32)[0])
        assert ss.derive(base, k, "seedseq-v1") == want & 0x7FFFFFFF, (base, k)


def test_run_0_keeps_the_base_seed_and_no_seed_stays_none():
    for scheme in ss.SCHEMES:
        assert ss.derive(3, 0, scheme) == 3
        assert ss.derive(None, 4, scheme) is None
    assert [ss.derive(100, k, "plus-k") for k in range(5)] == [100, 101, 102, 103, 104]


def test_suites_with_nearby_base_seeds_share_no_run_under_seedseq_v1():
    def seeds(base, scheme):
        return {ss.derive(base, k, scheme) for k in range(5)}
    assert len(seeds(10, "plus-k") & seeds(11, "plus-k")) == 4      # the defect
    assert seeds(10, "seedseq-v1").isdisjoint(seeds(11, "seedseq-v1"))
    every = [ss.derive(b, k, "seedseq-v1") for b in range(50) for k in range(10)]
    assert len(set(every)) == len(every)


def test_a_negative_base_seed_is_refused_under_seedseq_v1():
    assert ss.derive(-5, 2, "plus-k") == -3
    with pytest.raises(ValueError, match="seedseq-v1 takes a seed >= 0"):
        ss.derive(-5, 2, "seedseq-v1")


# --- expansion ------------------------------------------------------------------------------

def suite(tmp_path, **extra):
    (tmp_path / "s.xosc").write_text("<OpenSCENARIO/>")
    (tmp_path / "suite.yaml").write_text(yaml.safe_dump(
        {"scenarios": ["s.xosc"], "repetitions": 3, "seed": 1000, **extra}))
    return tmp_path / "suite.yaml"


def test_a_suite_seeds_its_runs_by_seedseq_v1_by_default(tmp_path):
    specs, _ = run.expand(suite(tmp_path), tmp_path)
    assert [s.seed for s in specs] == [ss.derive(1000, k, "seedseq-v1") for k in range(3)]
    assert specs[0].seed == 1000 and specs[1].seed != 1001
    assert all(s.seed_scheme == "seedseq-v1" for s in specs)


def test_a_suite_may_pin_plus_k(tmp_path):
    specs, _ = run.expand(suite(tmp_path, seed_scheme="plus-k"), tmp_path)
    assert [s.seed for s in specs] == [1000, 1001, 1002]
    assert all(s.seed_scheme == "plus-k" for s in specs)


def test_an_unknown_seed_scheme_is_refused(tmp_path):
    with pytest.raises(run.Refused, match="seed_scheme must be one of plus-k, seedseq-v1"):
        run.expand(suite(tmp_path, seed_scheme="random"), tmp_path)


def test_a_negative_suite_seed_under_seedseq_v1_is_refused(tmp_path):
    with pytest.raises(run.Refused, match="seedseq-v1 takes a seed >= 0"):
        run.expand(suite(tmp_path, seed=-1), tmp_path)


def test_runs_without_a_seed_have_no_scheme(tmp_path):
    (tmp_path / "s.xosc").write_text("<OpenSCENARIO/>")
    specs, _ = run.expand(tmp_path / "s.xosc", tmp_path, repeat=2)
    assert all(s.seed is None and s.seed_scheme is None for s in specs)


def test_a_base_seed_with_repeat_uses_the_default(tmp_path):
    """expand() given a base seed and no scheme: the default."""
    (tmp_path / "s.xosc").write_text("<OpenSCENARIO/>")
    specs, _ = run.expand(tmp_path / "s.xosc", tmp_path, repeat=3, seed=7)
    assert [s.seed for s in specs] == [ss.derive(7, k, "seedseq-v1") for k in range(3)]


def test_seeds_a_to_b_are_the_seeds_named(monkeypatch):
    """--seeds A-B: the user's own seeds, A to B, whatever the scheme (the ruling)."""
    seen = {}

    def fake_main(args, out, stack_command):
        seen.update(vars(args))
        return 0
    monkeypatch.setattr(run, "_main", fake_main)
    assert run.main(["x.xosc", "--seeds", "100-104"]) == 0
    assert (seen["seed"], seen["repeat"], seen["seed_scheme"]) == (100, 5, "plus-k")
    seen.clear()
    assert run.main(["x.xosc", "--repeat", "5"]) == 0
    assert seen["seed_scheme"] is None     # the suite's, or the default


def test_seeds_a_to_b_over_a_suite_overrides_its_scheme(tmp_path):
    specs, _ = run.expand(suite(tmp_path), tmp_path, repeat=3, seed=100, seed_scheme="plus-k")
    assert [s.seed for s in specs] == [100, 101, 102]


# --- the record and --resume ----------------------------------------------------------------

def test_the_record_names_its_scheme():
    r = results.RunResult("x", "passed", scenario={"file": "s.xosc", "repetition": 1,
                                                   "seed": 5, "seed_scheme": "seedseq-v1"})
    assert results.problems(r.to_dict()) == []
    bad = r.to_dict()
    bad["scenario"]["seed_scheme"] = 3
    assert "scenario.seed_scheme: expected a string or null" in results.problems(bad)


def suite_dir_with(tmp_path, schemes):
    """A suite directory whose linked runs recorded these schemes (None: no field, a run from
    before #48)."""
    d = tmp_path / "suites" / "s"
    d.mkdir(parents=True)
    for k, scheme in enumerate(schemes):
        r = tmp_path / "runs" / f"r{k}"
        r.mkdir(parents=True)
        sc = {"file": "s.xosc", "repetition": k, "seed": 1000 + k}
        if scheme is not None:
            sc["seed_scheme"] = scheme
        (r / "result.json").write_text(json.dumps({"scenario": sc}))
        (d / f"s_r{k}").symlink_to(r)
    return d


def test_resume_keeps_the_scheme_its_directory_was_begun_with(tmp_path):
    assert run.resume_scheme(suite_dir_with(tmp_path / "a", [None, None])) == "plus-k"
    assert run.resume_scheme(suite_dir_with(tmp_path / "b", ["seedseq-v1"])) == "seedseq-v1"
    assert run.resume_scheme(suite_dir_with(tmp_path / "c", [])) is None


def test_resume_refuses_a_directory_that_mixes_schemes(tmp_path):
    with pytest.raises(run.Refused, match="mixes seed schemes: plus-k .*seedseq-v1"):
        run.resume_scheme(suite_dir_with(tmp_path, [None, "seedseq-v1"]))


def test_reseed_rederives_every_spec_under_a_scheme(tmp_path):
    specs, _ = run.expand(suite(tmp_path), tmp_path)
    run.reseed(specs, "plus-k")
    assert [s.seed for s in specs] == [1000, 1001, 1002]
    assert all(s.seed_scheme == "plus-k" for s in specs)
