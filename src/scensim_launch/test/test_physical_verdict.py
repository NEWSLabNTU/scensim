"""Unit tests for physical_verdict and run_suite --physical-verdict (no ROS, no CARLA).

    python3 -m pytest src/scensim_launch/test
"""

import contextlib
import importlib.machinery
import importlib.util
import io
import json
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

_SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"


def _load(name):
    loader = importlib.machinery.SourceFileLoader(name, str(_SCRIPTS / name))
    spec = importlib.util.spec_from_loader(name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


pv = _load("physical_verdict")
rs = _load("run_suite")

JUNIT = """<?xml version="1.0"?>
<testsuites name="/x/scenario_test_runner" failures="0" errors="0" tests="1">
  <testsuite name="town01_rear_contact" failures="0" errors="0" tests="1">
    <testcase name="town01_rear_contact" />
  </testsuite>
</testsuites>
"""

XOSC = """<?xml version="1.0"?>
<OpenSCENARIO>
  <ParameterDeclarations>{params}</ParameterDeclarations>
  <Entities>
    <ScenarioObject name="ego">
      <ObjectController><Controller name="Autoware"><Properties>
        <Property name="isEgo" value="true"/>
      </Properties></Controller></ObjectController>
    </ScenarioObject>
    <ScenarioObject name="npc_rear"/>
  </Entities>
</OpenSCENARIO>
"""

NO_EGO_XOSC = """<?xml version="1.0"?>
<OpenSCENARIO><ParameterDeclarations/><Entities/></OpenSCENARIO>
"""

YAML = """OpenSCENARIO:
  ParameterDeclarations:
    ParameterDeclaration:
      - name: csbExpectedContacts
        parameterType: string
        value: "Pedestrian0, static"
  Entities:
    ScenarioObject:
      - name: ego
        ObjectController:
          Controller:
            name: Autoware
"""


def contact(name="npc_rear", impulse=1843.2, static=False, frame=412):
    return {"other_id": None if static else 233, "name": None if static else name,
            "type": "" if static else "vehicle.tesla.model3", "static": static,
            "first_ssv2_frame": frame, "first_sim_time": 21.05, "count": 37,
            "max_impulse": impulse}


def report(start, contacts=(), complete=True, episode=1, geometry=None):
    r = {"schema": 1, "episode": episode, "ego": "ego", "start_unix": start,
         "end_unix": start + 60, "complete": complete, "contacts": list(contacts)}
    if geometry is not None:
        r["geometry"] = geometry
    return r


def body(name="truck", fits=False):
    return {"name": name, "blueprint": "vehicle.carlamotors.firetruck",
            "declared": [12.0, 2.5, 3.5], "actual": [8.468, 2.891, 3.827], "fits": fits}


class Scratch(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self._tmp.name)
        self.contacts = self.dir / "contacts"
        self.contacts.mkdir()

    def tearDown(self):
        self._tmp.cleanup()

    def write_report(self, r):
        path = self.contacts / f"{r['start_unix']:.3f}_e{r['episode']}.json"
        path.write_text(json.dumps(r))
        return path

    def write(self, name, text):
        path = self.dir / name
        path.write_text(text)
        return path


class LoadReports(Scratch):
    def test_window_selects_by_ego_spawn_time_oldest_first(self):
        for t in (100.0, 200.0, 300.0):
            self.write_report(report(t))
        got = pv.load_reports(self.contacts, 150.0, 300.0)
        self.assertEqual([r["start_unix"] for r in got], [200.0, 300.0])

    def test_no_bounds_means_the_newest_alone(self):
        for t in (100.0, 300.0, 200.0):
            self.write_report(report(t))
        self.assertEqual([r["start_unix"] for r in pv.load_reports(self.contacts)], [300.0])

    def test_unknown_schema_and_garbage_are_skipped(self):
        self.write_report(dict(report(100.0), schema=99))
        (self.contacts / "bad.json").write_text("{not json")
        self.assertEqual(pv.load_reports(self.contacts, 0, 1e12), [])

    def test_a_missing_directory_is_no_reports(self):
        self.assertEqual(pv.load_reports(self.dir / "nope", 0, 1), [])

    def test_iso_times_parse(self):
        self.assertEqual(pv.parse_time("1791683599.5"), 1791683599.5)
        self.assertEqual(pv.parse_time("2026-10-11T01:53:19.572Z"), 1791683599.572)


class Judge(unittest.TestCase):
    def test_no_contacts_passes(self):
        kind, _, msg = pv.judge([report(1.0)])
        self.assertEqual(kind, "pass", msg)

    def test_an_undeclared_contact_fails_and_names_it(self):
        kind, type_, msg = pv.judge([report(1.0, [contact()])])
        self.assertEqual((kind, type_), ("failure", "UndeclaredContact"))
        self.assertIn("'npc_rear'", msg)
        self.assertIn("SSv2 frame 412", msg)
        self.assertIn("1843.2", msg)

    def test_a_declared_contact_passes(self):
        kind, _, msg = pv.judge([report(1.0, [contact()])], expected={"npc_rear"})
        self.assertEqual(kind, "pass", msg)

    def test_static_world_needs_its_own_declaration(self):
        r = [report(1.0, [contact(static=True)])]
        self.assertEqual(pv.judge(r, expected={"npc_rear"})[0], "failure")
        self.assertIn("static world", pv.judge(r)[2])
        self.assertEqual(pv.judge(r, expected={"static"})[0], "pass")

    def test_a_wheel_on_a_rock_is_named_as_one(self):
        """Issue 203, the user's policy (b): a wheel on a rock is a static contact, judged by the
        floor and allowed by `static`, and its line says it was a wheel on a rock."""
        rock = dict(contact(impulse=36.7, static=True), type="wheel_on_rock:2")
        kind, type_, msg = pv.judge([report(1.0, [rock])], min_impulse=10.0)
        self.assertEqual((kind, type_), ("failure", "UndeclaredContact"))
        self.assertTrue(msg.startswith("static world (wheel 2 on a rock) 36.7 N*s"), msg)
        self.assertEqual(pv.judge([report(1.0, [rock])], expected={"static"})[0], "pass")

    def test_the_first_line_names_the_contact_its_impulse_and_the_floor(self):
        _, _, msg = pv.judge([report(1.0, [contact(impulse=5470.54)])], min_impulse=10.0)
        self.assertTrue(msg.splitlines()[0].startswith(
            "'npc_rear' (vehicle.tesla.model3) 5470.5 N*s (static floor 10 N*s): 1 contact(s)"),
            msg.splitlines()[0])

    def test_min_impulse_filters_the_static_world_only(self):
        r = [report(1.0, [contact(impulse=5.0, static=True)])]
        self.assertEqual(pv.judge(r, min_impulse=10.0)[0], "pass")
        self.assertEqual(pv.judge(r, min_impulse=5.0)[0], "failure")

    def test_an_actor_touch_under_the_floor_still_fails(self):
        """Issue 189 (243's probes, 133's ruling): a pedestrian brush at 5 or 0 N*s fails."""
        for imp in (5.0, 0.0):
            r = [report(1.0, [contact(name="ped", impulse=imp)])]
            kind, type_, msg = pv.judge(r, min_impulse=10.0)
            self.assertEqual((kind, type_), ("failure", "UndeclaredContact"), (imp, msg))
            self.assertIn("'ped'", msg)

    def test_the_first_line_names_three_contacts_then_how_many_more(self):
        r = [report(1.0, [contact(name=f"n{i}", impulse=100.0 + i) for i in range(5)])]
        head = pv.judge(r, min_impulse=10.0)[2].splitlines()[0]
        self.assertIn("'n2'", head)
        self.assertNotIn("'n3'", head)
        self.assertIn(", +2 more (static floor 10 N*s): 5 contact(s)", head)

    def test_no_report_is_an_error_unless_there_is_no_ego(self):
        kind, type_, _ = pv.judge([])
        self.assertEqual((kind, type_), ("error", "NoContactReport"))
        kind, _, msg = pv.judge([], has_ego=False)
        self.assertEqual((kind, msg), ("pass", "no ego in scenario"))

    def test_an_incomplete_report_is_an_error(self):
        kind, type_, msg = pv.judge([report(1.0), report(2.0, complete=False)])
        self.assertEqual((kind, type_), ("error", "IncompleteContactReport"), msg)

    def test_a_contact_outranks_an_incomplete_report(self):
        kind, _, _ = pv.judge([report(1.0, [contact()], complete=False)])
        self.assertEqual(kind, "failure")

    def test_variants_are_numbered_in_the_message(self):
        _, _, msg = pv.judge([report(1.0), report(2.0, [contact()])])
        self.assertIn("run 2/2", msg)


class Geometry(unittest.TestCase):
    def test_only_bodies_outside_tolerance_are_noted_once_each(self):
        reports = [report(1.0, geometry=[body(), body("car", fits=True)]),
                   report(2.0, geometry=[body()])]
        notes = pv.geometry_notes(reports)
        self.assertEqual(len(notes), 1, notes)
        self.assertIn("'truck'", notes[0])
        self.assertIn("12.00 x 2.50 x 3.50", notes[0])
        self.assertIn("vehicle.carlamotors.firetruck", notes[0])
        self.assertIn("-3.53", notes[0])

    def test_a_021_report_has_no_geometry(self):
        self.assertEqual(pv.geometry_notes([report(1.0)]), [])

    def test_geometry_never_changes_the_verdict(self):
        self.assertEqual(pv.judge([report(1.0, geometry=[body()])])[0], "pass")


class ScenarioFiles(Scratch):
    def test_xosc_expected_contacts_and_ego(self):
        param = ('<ParameterDeclaration name="csbExpectedContacts" parameterType="string" '
                 'value="npc_rear, static"/>')
        path = self.write("s.xosc", XOSC.format(params=param))
        self.assertEqual(pv.expected_contacts(path), {"npc_rear", "static"})
        self.assertTrue(pv.scenario_has_ego(path))

    def test_xosc_without_the_parameter_expects_nothing(self):
        path = self.write("s.xosc", XOSC.format(params=""))
        self.assertEqual(pv.expected_contacts(path), set())

    def test_yaml_expected_contacts_and_ego(self):
        path = self.write("s.yaml", YAML)
        self.assertEqual(pv.expected_contacts(path), {"Pedestrian0", "static"})
        self.assertTrue(pv.scenario_has_ego(path))

    def test_no_ego(self):
        self.assertFalse(pv.scenario_has_ego(self.write("n.xosc", NO_EGO_XOSC)))


class ApplyToJunit(Scratch):
    def cases(self, path):
        root = ET.parse(path).getroot()
        return root, root.find("testsuite").findall("testcase")

    def test_a_failure_is_added_and_counts_follow(self):
        junit = self.write("result.junit.xml", JUNIT)
        pv.apply_to_junit(junit, "failure", "CarlaContact", "line one\nline two")
        root, cases = self.cases(junit)
        self.assertEqual([c.get("name") for c in cases], ["town01_rear_contact", "carla_contact"])
        self.assertEqual(cases[0].find("failure"), None, "SSv2's testcase untouched")
        fail = cases[1].find("failure")
        self.assertEqual(fail.get("message"), "line one")
        self.assertEqual(fail.text, "line one\nline two")
        for node in (root, root.find("testsuite")):
            self.assertEqual((node.get("tests"), node.get("failures"), node.get("errors")),
                             ("2", "1", "0"))

    def test_geometry_notes_go_to_system_out_on_pass_and_failure(self):
        junit = self.write("result.junit.xml", JUNIT)
        pv.apply_to_junit(junit, "pass", "", "1 run(s), no unexpected contact", ["body note"])
        out = self.cases(junit)[1][1].find("system-out").text
        self.assertIn("no unexpected contact", out)
        self.assertIn("body note", out)
        pv.apply_to_junit(junit, "failure", "CarlaContact", "hit", ["body note"])
        tc = self.cases(junit)[1][1]
        self.assertEqual(tc.find("failure").text, "hit")
        self.assertEqual(tc.find("system-out").text, "body note")

    def test_applying_twice_replaces(self):
        junit = self.write("result.junit.xml", JUNIT)
        pv.apply_to_junit(junit, "failure", "CarlaContact", "x")
        pv.apply_to_junit(junit, "pass", "", "ok")
        root, cases = self.cases(junit)
        self.assertEqual(len(cases), 2)
        self.assertEqual(root.get("failures"), "0")


class Cli(Scratch):
    def test_end_to_end_failure_then_declared_pass(self):
        junit = self.write("result.junit.xml", JUNIT)
        self.write_report(report(1000.0, [contact()]))
        scen = self.write("s.xosc", XOSC.format(params=""))
        argv = [str(junit), "--contacts", str(self.contacts), "--scenario", str(scen)]
        self.assertEqual(pv.main(argv), 1)
        param = ('<ParameterDeclaration name="csbExpectedContacts" parameterType="string" '
                 'value="npc_rear"/>')
        scen.write_text(XOSC.format(params=param))
        self.assertEqual(pv.main(argv), 0)

    def test_as_a_scensim_judge_it_reads_every_report_of_the_run_and_no_other(self):
        """G42: without --contacts, SCENSIM_RUN_DIR's contacts/ (the run's own reports, all of
        them: a contact in the older of two variants still fails), never ~/.ros's."""
        import os
        from unittest import mock
        junit = self.write("result.junit.xml", JUNIT)
        self.write_report(report(1000.0, [contact()], episode=1))
        self.write_report(report(2000.0, [], episode=2))
        with mock.patch.dict(os.environ, {"SCENSIM_RUN_DIR": str(self.dir),
                                          "ROS_HOME": str(self.dir / "elsewhere")}):
            self.assertEqual(pv.main([str(junit)]), 1)
            for f in self.contacts.glob("*.json"):
                f.unlink()
            self.write_report(report(3000.0, [], episode=1))
            self.assertEqual(pv.main([str(junit)]), 0)

    def test_missing_junit_is_a_usage_error(self):
        self.assertEqual(pv.main([str(self.dir / "none.xml")]), 2)


def trace_entity(name, kind, role="scenario"):
    return {"type": "entity", "frame": 0, "name": name, "kind": kind, "role": role}


def trace_frame(n, flags=None):
    ents = {name: {"flags": list(f)} for name, f in (flags or {}).items()}
    return {"type": "frame", "frame": n, "entities": ents}


class NotObserved(Scratch):
    """Issue 345 (option 1): an entity CARLA cannot report a contact with -- a pedestrian posed
    with physics off, commanded (092 K12) or kinematic -- is named "not observed", and box_gap
    judges it, so carla_contact's pass is never read as a pass about it."""

    def write_trace(self, lines, npc_motion="tracked"):
        d = self.dir / "gap_trace"
        d.mkdir(exist_ok=True)
        ep = {"type": "episode", "schema": 3, "episode": 1, "npc_motion": npc_motion}
        (d / "t_1.jsonl").write_text("".join(json.dumps(x) + "\n" for x in [ep, *lines]))
        return d

    def test_a_commanded_pedestrian_is_not_observed(self):
        d = self.write_trace([trace_entity("ego", "ego", "ego"),
                              trace_entity("walker", "pedestrian", "model"),
                              trace_entity("van", "misc_object"), trace_frame(1)])
        got = pv.not_observed(d)
        self.assertEqual([n for n, _ in got], ["walker"])
        self.assertIn("commanded", got[0][1])
        self.assertIn("physics off", got[0][1])

    def test_a_commanded_vehicle_keeps_its_collider_and_is_observed(self):
        # a physics-off vehicle keeps a kinematic collider (collision_monitor): CARLA sees it
        d = self.write_trace([trace_entity("ego", "ego", "ego"),
                              trace_entity("car", "vehicle", "model"), trace_frame(1)])
        self.assertEqual(pv.not_observed(d), [])

    def test_a_tracked_pedestrian_is_observed(self):
        d = self.write_trace([trace_entity("ego", "ego", "ego"),
                              trace_entity("ped", "pedestrian"), trace_frame(1)])
        self.assertEqual(pv.not_observed(d), [])

    def test_kinematic_pedestrians_are_not_observed(self):
        d = self.write_trace([trace_entity("ego", "ego", "ego"),
                              trace_entity("ped", "pedestrian"), trace_frame(1)],
                             npc_motion="kinematic")
        self.assertEqual([n for n, _ in pv.not_observed(d)], ["ped"])
        d = self.write_trace([trace_entity("ego", "ego", "ego"),
                              trace_entity("ped", "pedestrian"),
                              trace_frame(1), trace_frame(2, {"ped": ["kinematic"]})])
        got = pv.not_observed(d)
        self.assertEqual([n for n, _ in got], ["ped"])
        self.assertIn("kinematic", got[0][1])

    def test_no_trace_names_nothing(self):
        self.assertEqual(pv.not_observed(self.dir / "gap_trace"), [])

    def test_the_junit_and_the_message_name_it(self):
        import os
        from unittest import mock
        junit = self.write("result.junit.xml", JUNIT)
        self.write_report(report(1000.0, []))
        self.write_trace([trace_entity("ego", "ego", "ego"),
                          trace_entity("walker", "pedestrian", "model"), trace_frame(1)])
        out = io.StringIO()
        with mock.patch.dict(os.environ, {"SCENSIM_RUN_DIR": str(self.dir)}), \
                contextlib.redirect_stdout(out):
            self.assertEqual(pv.main([str(junit)]), 0)
        last = out.getvalue().strip().splitlines()[-1]
        self.assertIn("not observed: 'walker'", last)
        self.assertIn("box_gap", last)
        tc = [c for c in ET.parse(junit).getroot().iter("testcase") if c.get("name") == pv.TESTCASE][0]
        props = {p.get("name"): p.get("value") for p in tc.iter("property")}
        self.assertEqual(props.get(pv.NOT_OBSERVED), "walker")
        self.assertIn("not observed: 'walker'", tc.find("system-out").text)

    def test_the_actors_it_failed_on_are_named_in_the_junit(self):
        junit = self.write("result.junit.xml", JUNIT)
        self.write_report(report(1000.0, [contact("npc_rear"), contact(static=True, impulse=50.0)]))
        self.assertEqual(pv.main([str(junit), "--contacts", str(self.contacts)]), 1)
        tc = [c for c in ET.parse(junit).getroot().iter("testcase") if c.get("name") == pv.TESTCASE][0]
        props = {p.get("name"): p.get("value") for p in tc.iter("property")}
        self.assertEqual(props.get(pv.CONTACTED), "npc_rear")

    def test_without_a_trace_the_junit_is_as_before(self):
        junit = self.write("result.junit.xml", JUNIT)
        self.write_report(report(1000.0, []))
        self.assertEqual(pv.main([str(junit), "--contacts", str(self.contacts)]), 0)
        tc = [c for c in ET.parse(junit).getroot().iter("testcase") if c.get("name") == pv.TESTCASE][0]
        self.assertEqual(list(tc.iter("property")), [])


class RunSuiteJoin(Scratch):
    def result(self, start, end, params=""):
        scen = self.write("town01_rear_contact.xosc", XOSC.format(params=params))
        r = rs.ScenarioResult(stem="town01_rear_contact", path=scen, output=self.dir)
        r.started_unix, r.ended_unix = start, end
        r.cases = [rs.Case(name="town01_rear_contact", classname="town01_rear_contact")]
        return r

    def test_the_run_window_picks_this_runs_reports(self):
        self.write_report(report(50.0, [contact()]))   # an earlier scenario's
        self.write_report(report(150.0))
        r = self.result(100.0, 200.0)
        rs.add_physical_verdict(r, self.contacts, pv=pv)
        self.assertEqual([c.kind for c in r.cases], ["pass", "pass"])
        self.assertEqual(r.cases[1].name, "carla_contact")

    def test_ssv2_pass_and_carla_contact_fail_side_by_side(self):
        self.write_report(report(150.0, [contact()]))
        r = self.result(100.0, 200.0)
        rs.add_physical_verdict(r, self.contacts, pv=pv)
        self.assertEqual([c.kind for c in r.cases], ["pass", "failure"])
        self.assertFalse(r.passed)
        suite = rs.build_suite_xml([r]).getroot()
        self.assertEqual((suite.get("tests"), suite.get("failures")), ("2", "1"))

    def test_geometry_notes_reach_the_suite_xml(self):
        self.write_report(report(150.0, geometry=[body()]))
        r = self.result(100.0, 200.0)
        rs.add_physical_verdict(r, self.contacts, pv=pv)
        self.assertEqual(r.cases[1].kind, "pass")
        self.assertIn("'truck'", r.cases[1].out)
        suite = rs.build_suite_xml([r]).getroot()
        out = suite.find("testsuite").findall("testcase")[1].find("system-out")
        self.assertIn("firetruck", out.text)

    def test_a_scenario_preflight_refused_gets_no_testcase(self):
        r = self.result(None, None)
        rs.add_physical_verdict(r, self.contacts, pv=pv)
        self.assertEqual(len(r.cases), 1)


if __name__ == "__main__":
    unittest.main()
