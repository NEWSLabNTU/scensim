"""The claim spec and the system under test (testing framework step 2, the spec part; plan
task 3; docs/design/testing-framework.md sections 2.2 and 2.4)."""
import json

import pytest

from scensim import claim

SPEC = """\
id: walker_night_p05
scenario: scenarios/projects/demo/scenarios/walker.xosc
requirements: [no_contact, ttc_min]
p0: 0.05
test: zero_failure
run_seed: 7
reason_table: {version: 2}
scales: {no_contact: 1.0, ttc_min: 1.5}
system:
  pilot: {kind: simple, overlays: null, autoware_overlay: null, component: null}
  car: "%s"
  world: "carla-0.9.16:Town01:map:sha256:%s"
  simulator: {name: carla, version: 0.9.16}
  scensim: 98e2d00e
""" % ("a" * 64, "b" * 64)


def spec_file(tmp_path, text=SPEC, extra=""):
    p = tmp_path / "claim.yaml"
    p.write_text(text + extra)
    return p


def run_of(spec, **change):
    """A result and its sample.json as a run of `spec`'s system would write them."""
    s = spec.system
    result = {"verdict": "passed", "pilots": {"ego": {"kind": s["pilot"]["kind"],
                                                      "vehicle": "tesla_model3"}},
              "provenance": {"swb": s["scensim"], "simulator": s["simulator"]["name"],
                             "carla": {"version": s["simulator"]["version"]}}}
    sample = {"car": {"name": "tesla_model3", "spec_hash": s["car"]},
              "world": {"name": "Town01", "hash": s["world"]}}
    for k, v in change.items():
        if k == "spec_hash":
            sample["car"]["spec_hash"] = v
        elif k == "swb":
            result["provenance"]["swb"] = v
    return result, sample


def test_spec_defaults(tmp_path):
    s = claim.load_spec(spec_file(tmp_path))
    assert s.harness_cap == 0.02 and s.alpha == 0.05
    assert s.critical_cells == [] and s.budget is None and s.test == "zero_failure"


def test_retry_refused(tmp_path):
    with pytest.raises(claim.ClaimRefused, match="retry"):
        claim.load_spec(spec_file(tmp_path, extra="retry: {on: error}\n"))


def test_opened_spec_frozen(tmp_path):
    s = claim.load_spec(spec_file(tmp_path))
    d = claim.open_claim(s, tmp_path / "claims")
    assert claim.load_opened(d) == s
    p = d / "spec.json"
    doc = json.loads(p.read_text())
    doc["p0"] = 0.1
    p.write_text(json.dumps(doc))
    with pytest.raises(claim.ClaimRefused, match="sha256"):
        claim.load_opened(d)


def test_an_opened_id_is_not_opened_again(tmp_path):
    s = claim.load_spec(spec_file(tmp_path))
    claim.open_claim(s, tmp_path / "claims")
    with pytest.raises(claim.ClaimRefused, match="walker_night_p05.*already"):
        claim.open_claim(s, tmp_path / "claims")


def test_system_mismatch_named(tmp_path):
    s = claim.load_spec(spec_file(tmp_path))
    a = claim.system_under_test(*run_of(s))
    b = claim.system_under_test(*run_of(s, spec_hash="c" * 64))
    assert claim.same_system(a, b) == ["car"]
    assert claim.same_system(a, s.system) == []


def test_system_under_test_keys(tmp_path):
    s = claim.load_spec(spec_file(tmp_path))
    sut = claim.system_under_test(*run_of(s))
    assert sorted(sut) == ["car", "pilot", "scensim", "simulator", "world"]
    assert sut["car"] == "a" * 64 and sut["simulator"] == {"name": "carla", "version": "0.9.16"}


def test_test_kind(tmp_path):
    with pytest.raises(claim.ClaimRefused, match="test 'sprt'"):
        claim.load_spec(spec_file(tmp_path, SPEC.replace("zero_failure", "sprt")))
    with pytest.raises(claim.ClaimRefused, match="mixture.*budget"):
        claim.load_spec(spec_file(tmp_path, SPEC.replace("zero_failure", "mixture")))
    s = claim.load_spec(spec_file(tmp_path, SPEC.replace("zero_failure", "mixture"),
                                  "budget: 900\n"))
    assert s.test == "mixture" and s.budget == 900


def test_problems_lists_every_problem():
    import yaml
    doc = yaml.safe_load(SPEC)
    doc.update(p0=1.5, alpha=0, harness_cap=-1, colour="red")
    del doc["run_seed"]
    out = claim.problems(doc)
    for want in ("p0", "alpha", "harness_cap", "colour", "run_seed"):
        assert any(want in p for p in out), (want, out)


def test_step2_refusals(tmp_path):
    """Acceptance, section 11 step 2 (spec part): a spec with retry, a change to an opened
    spec and a run of another system are refused, each message naming its cause."""
    with pytest.raises(claim.ClaimRefused) as e:
        claim.load_spec(spec_file(tmp_path, extra="retry: {on: error}\n"))
    assert "retry" in str(e.value)
    s = claim.load_spec(spec_file(tmp_path))
    d = claim.open_claim(s, tmp_path / "claims")
    (d / "spec.json").write_text((d / "spec.json").read_text().replace("0.05", "0.5", 1))
    with pytest.raises(claim.ClaimRefused) as e:
        claim.load_opened(d)
    assert "sha256" in str(e.value) and "spec.json" in str(e.value)
    with pytest.raises(claim.ClaimRefused) as e:
        claim.check_system(s, *run_of(s, swb="0123abcd"))
    assert "scensim" in str(e.value) and "0123abcd" in str(e.value)
    assert claim.check_system(s, *run_of(s)) == s.system


def test_isaac_version_is_read_from_its_install(tmp_path):
    """Two Isaac builds are two systems (133, 2026-12-02): the version comes from the isaacsim
    package in the install's venv; None when there is none."""
    from scensim import isaac
    assert isaac.version(tmp_path) is None
    d = tmp_path / "venv/lib/python3.12/site-packages/isaacsim-6.2.0.0.dist-info"
    d.mkdir(parents=True)
    (d / "METADATA").write_text("Metadata-Version: 2.1\nName: isaacsim\nVersion: 6.2.0.0\n")
    assert isaac.version(tmp_path) == "6.2.0.0"
    assert isaac.version("") is None


def test_an_isaac_run_names_its_version(tmp_path):
    s = claim.load_spec(spec_file(tmp_path))
    result, sample = run_of(s)
    result["provenance"] = {"swb": s.system["scensim"], "simulator": "isaac",
                            "isaac": {"physics_hz": 120, "version": "6.2.0.0"}}
    assert claim.system_under_test(result, sample)["simulator"] == {"name": "isaac",
                                                                    "version": "6.2.0.0"}


def test_an_unknown_simulator_version_is_refused(tmp_path):
    """A version of None would make every build of a simulator one system."""
    text = SPEC.replace("simulator: {name: carla, version: 0.9.16}",
                        "simulator: {name: isaac, version: null}")
    with pytest.raises(claim.ClaimRefused, match="simulator version unknown"):
        claim.load_spec(spec_file(tmp_path, text))
    s = claim.load_spec(spec_file(tmp_path))
    result, sample = run_of(s)
    result["provenance"]["carla"] = {}
    with pytest.raises(claim.ClaimRefused, match="simulator version unknown"):
        claim.check_system(s, result, sample)
