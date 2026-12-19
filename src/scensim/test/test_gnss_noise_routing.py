"""Issue 195 A9: the GNSS receiver's error is a project setting, the pilot's `gnss_noise_*`
arguments, which scensim routes to the simulator's vehicle side (acb's parameters on CARLA,
aib's ego config `gnss` block on Isaac) with an explicit seed, so a scensim run reproduces."""

import pytest

from scensim import stack

import test_stack
from test_stack import make


@pytest.fixture
def where(host):
    """test_stack's seat and logs under tmp."""
    return test_stack.where.__wrapped__(host)


@pytest.fixture
def aib_ego(tmp_path, monkeypatch):
    base = tmp_path / "aib" / "ego.yaml"
    base.parent.mkdir()
    base.write_text("rig: tesla_model3.rig.yaml\ndomain: 1\n")
    monkeypatch.setattr(stack, "aib_ego_config", lambda: base)
    return base


def _with_args(d, args: str):
    tb = d / "testbench.yaml"
    text = tb.read_text()
    assert "kind: autoware" in text
    tb.write_text(text.replace("kind: autoware", f"kind: autoware, args: {{{args}}}", 1))


def test_an_isaac_ego_gets_an_explicit_seed(where, maps_hub, aib_ego):
    d = make(where, template="isaac")
    p = stack.plan(project_arg=str(d))
    assert p.record["isaac_ego"]["config"]["gnss"] == {"seed": 0}
    assert f"ego:={p.stack_dir / stack.ISAAC_EGO}" in p.launch_args["sim_args"]


def test_the_pilots_gnss_args_reach_the_isaac_ego_config(where, maps_hub, aib_ego):
    d = make(where, template="isaac")
    _with_args(d, "gnss_noise_horizontal_stddev_m: 0.05, gnss_noise_enabled: true, "
                  "gnss_noise_seed: 7")
    gnss = stack.plan(project_arg=str(d)).record["isaac_ego"]["config"]["gnss"]
    assert gnss == {"horizontal_stddev_m": 0.05, "enabled": True, "seed": 7}


def test_a_fresh_seed_is_asked_for_by_minus_one(where, maps_hub, aib_ego):
    d = make(where, template="isaac")
    _with_args(d, "gnss_noise_seed: -1")
    assert stack.plan(project_arg=str(d)).record["isaac_ego"]["config"]["gnss"] == {"seed": None}


def test_gnss_args_layer_onto_a_users_ego_config(where, maps_hub, aib_ego, tmp_path):
    d = make(where, template="isaac")
    _with_args(d, "gnss_noise_horizontal_stddev_m: 0.05")
    (d / "config").mkdir(exist_ok=True)
    (d / "config" / "my_ego.yaml").write_text("rig: x.rig.yaml\ngnss: {vertical_stddev_m: 0.1}\n")
    tb = d / "testbench.yaml"
    tb.write_text(tb.read_text() + "isaac: {ego: config/my_ego.yaml}\n")
    cfg = stack.plan(project_arg=str(d)).record["isaac_ego"]["config"]
    assert cfg["rig"].endswith("x.rig.yaml")
    assert cfg["gnss"] == {"vertical_stddev_m": 0.1, "horizontal_stddev_m": 0.05, "seed": 0}


def test_a_carla_ego_gets_an_explicit_seed(where, maps_hub):
    d = make(where)
    p = stack.plan(project_arg=str(d))
    sided = [e for e in p.record["pilot_entries"] if e["kind"] == "autoware"]
    assert sided and all(e["args"]["gnss_noise_seed"] == 0 for e in sided)


def test_a_carla_egos_own_seed_is_kept(where, maps_hub):
    d = make(where)
    _with_args(d, "gnss_noise_seed: 7")
    p = stack.plan(project_arg=str(d))
    [e] = [e for e in p.record["pilot_entries"] if e["kind"] == "autoware"][:1]
    assert e["args"]["gnss_noise_seed"] == 7


# Issue 195 L1b: the receiver's heading (GnssInsOrientationStamped), its error beside the
# position's, and the stack's record of where Autoware's GNSS yaw comes from.

def test_the_heading_error_reaches_the_isaac_ego_config(where, maps_hub, aib_ego):
    d = make(where, template="isaac")
    _with_args(d, "gnss_noise_heading_stddev_deg: 0.5, gnss_noise_attitude_stddev_deg: 0.1")
    gnss = stack.plan(project_arg=str(d)).record["isaac_ego"]["config"]["gnss"]
    assert gnss == {"heading_stddev_deg": 0.5, "attitude_stddev_deg": 0.1, "seed": 0}


def test_a_heading_error_that_is_not_a_number_is_refused(where, maps_hub, aib_ego):
    d = make(where, template="isaac")
    _with_args(d, "gnss_noise_heading_stddev_deg: wide")
    with pytest.raises(stack.StackRefused, match="gnss_noise_heading_stddev_deg"):
        stack.plan(project_arg=str(d))


def test_a_carla_ego_keeps_its_heading_error_for_acb(where, maps_hub):
    d = make(where)
    _with_args(d, "gnss_noise_heading_stddev_deg: 0.5")
    p = stack.plan(project_arg=str(d))
    [e] = [e for e in p.record["pilot_entries"] if e["kind"] == "autoware"][:1]
    assert e["args"]["gnss_noise_heading_stddev_deg"] == "0.5"   # a double for acb (#292)


def test_an_isaac_stack_records_the_gnss_yaw_source(where, maps_hub, aib_ego):
    d = make(where, template="isaac")
    assert stack.plan(project_arg=str(d)).record["gnss_yaw_source"] == "ins"


def test_a_carla_stack_records_the_gnss_yaw_source(where, maps_hub):
    assert stack.plan(project_arg=str(make(where))).record["gnss_yaw_source"] == "ins"


# Issue 195 L1d: the pose initializer's GNSS particles spread as the receiver errs, (3 sigma)^2
# floored at 0.01 m^2, the autoware pilot's gnss_particle_variance.

def _autoware_args(p):
    return [e["args"] for e in p.record["pilot_entries"] if e["kind"] == "autoware"]


def test_the_particle_variance_defaults_to_the_rtk_floor(where, maps_hub):
    args = _autoware_args(stack.plan(project_arg=str(make(where))))
    assert args and all(a["gnss_particle_variance"] == 0.01 for a in args)


def test_the_particle_variance_follows_a_noisier_receiver(where, maps_hub):
    d = make(where)
    _with_args(d, "gnss_noise_horizontal_stddev_m: 0.5")
    [a] = _autoware_args(stack.plan(project_arg=str(d)))[:1]
    assert a["gnss_particle_variance"] == pytest.approx(2.25)


def test_the_particle_variance_reaches_an_isaac_pilot_too(where, maps_hub, aib_ego):
    d = make(where, template="isaac")
    _with_args(d, "gnss_noise_horizontal_stddev_m: 0.1")
    [a] = _autoware_args(stack.plan(project_arg=str(d)))[:1]
    assert a["gnss_particle_variance"] == pytest.approx(0.09)


def test_a_projects_own_particle_variance_is_kept(where, maps_hub):
    # the scensim profile's argument: only that profile takes it (issue 180)
    d = make(where)
    _with_args(d, "gnss_particle_variance: 0.5")
    tb = d / "testbench.yaml"
    tb.write_text(tb.read_text().replace("kind: autoware,",
                                         "kind: autoware, autoware_profile: scensim,", 1))
    [a] = _autoware_args(stack.plan(project_arg=str(d)))[:1]
    assert a["gnss_particle_variance"] == 0.5


def test_a_stock_pilots_own_particle_variance_is_refused_by_name(where, maps_hub):
    # a stock pilot would ignore it: refused, not kept (issue 180)
    d = make(where)
    _with_args(d, "gnss_particle_variance: 0.5")
    with pytest.raises(stack.StackRefused, match=r"pilots\.ego\.args\.gnss_particle_variance"):
        stack.plan(project_arg=str(d))


def test_particle_variance_rule():
    assert stack.gnss_particle_variance({}) == 0.01
    assert stack.gnss_particle_variance({"gnss_noise_horizontal_stddev_m": 0.02}) == 0.01
    assert stack.gnss_particle_variance({"gnss_noise_horizontal_stddev_m": "0.2"}) == \
        pytest.approx(0.36)
    assert stack.gnss_particle_variance({"gnss_noise_enabled": False,
                                         "gnss_noise_horizontal_stddev_m": 0.5}) == 0.01


def test_an_isaac_stack_records_its_seeded_ego(where, maps_hub, aib_ego):
    # scensim #148: the run sets this ego's seed on the world server's ego node
    d = make(where, template="isaac")
    rec = stack.plan(project_arg=str(d)).record
    ego = next(p["entity"] for p in rec["pilots"])
    assert rec["isaac_gnss"] == {"entity": ego, "node": "/isaac_vehicle"}


def test_a_disabled_isaac_receiver_takes_no_run_seed(where, maps_hub, aib_ego):
    d = make(where, template="isaac")
    _with_args(d, "gnss_noise_enabled: false")
    assert "isaac_gnss" not in stack.plan(project_arg=str(d)).record


def test_a_carla_stack_records_no_isaac_ego(where, maps_hub):
    d = make(where)
    assert "isaac_gnss" not in stack.plan(project_arg=str(d)).record
