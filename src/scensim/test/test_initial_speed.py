"""scensim issue 204: an Init speed on seats. A world server with INITIAL_SPEED (CARLA's) starts
an entity at it, so a model entity's Init speed (issue 175) is no longer the batch's only there;
Isaac's does not yet, and keeps the refusal. An Autoware ego cannot start moving (localization,
engage), so its Init speed is refused by name whatever the simulator."""
from pathlib import Path

from scensim import attachments as at
from scensim import project as P
from test_attachments import _platoon_with_init_speed
from test_project import DRIVE, make

SPEED = ('<PrivateAction><LongitudinalAction><SpeedAction><SpeedActionDynamics '
         'dynamicsShape="step" value="0" dynamicsDimension="time"/><SpeedActionTarget>'
         '<AbsoluteTargetSpeed value="{v}"/></SpeedActionTarget></SpeedAction>'
         '</LongitudinalAction></PrivateAction>')


def _with_ego_speed(v):
    i = DRIVE.index('<Private entityRef="ego">') + len('<Private entityRef="ego">')
    return DRIVE[:i] + SPEED.format(v=v) + DRIVE[i:]


def test_init_speeds_reads_each_entitys_absolute_target(tmp_path):
    f = tmp_path / "s.xosc"
    f.write_text(_with_ego_speed("$ego_speed"))
    assert at.init_speeds(f) == {"ego": "$ego_speed"}
    f.write_text(DRIVE)
    assert at.init_speeds(f) == {}


def _found(sim, tmp_path):
    f = _platoon_with_init_speed(tmp_path)
    sc = P.read_scenario(f)
    return [x for x in P.check_scenario(tmp_path, sc, {"simulator": sim}) if "issue 175" in x.what]


def test_a_model_entitys_init_speed_runs_on_carla(tmp_path):
    assert _found("carla", tmp_path) == []
    assert at.initial_speed_problems(tmp_path / "scenarios" / "platoon.xosc",
                                     P.read_scenario(tmp_path / "scenarios" / "platoon.xosc")
                                     .entities, simulator="carla") == []


def test_isaac_still_refuses_it_naming_204(tmp_path):
    (f,) = _found("isaac", tmp_path)
    assert f.refused and "issue 204" in f.what and "isaac" in f.what


def _autoware(tmp, v, kind="autoware"):
    tb = f"simulator: carla\nassets: []\npilots:\n  ego: {{kind: {kind}, vehicle: tesla_model3}}\n"
    return make(tmp, tb, scenarios={"drive.xosc": _with_ego_speed(v)})


def _speed_findings(d):
    sc = P.read_scenario(d / "scenarios" / "drive.xosc")
    return [x for x in P.check_scenario(d, sc, P.config.project_settings(d))
            if "Init speed" in x.what]


def test_an_autoware_ego_at_speed_is_refused_by_name(tmp_path):
    (f,) = _speed_findings(_autoware(tmp_path, "8.0"))
    assert f.refused and "entity ego" in f.what and "autoware" in f.what
    assert "issue 204" in f.what


def test_a_parameter_speed_is_refused_too(tmp_path):
    """$ego_speed may be anything a sample draws: refused unless written as 0."""
    assert _speed_findings(_autoware(tmp_path, "$ego_speed"))


def test_an_autoware_ego_at_rest_and_a_simple_pilot_at_speed_are_not(tmp_path):
    assert not _speed_findings(_autoware(tmp_path, "0"))
    import shutil
    shutil.rmtree(tmp_path / "proj")
    assert not _speed_findings(_autoware(tmp_path, "8.0", kind="simple"))
