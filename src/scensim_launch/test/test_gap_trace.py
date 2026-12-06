"""Unit tests for gap_trace, the gap trace reader (roadmap 024 step 3).

No ROS, no CARLA:

    python3 -m pytest src/scensim_launch/test/test_gap_trace.py
"""

import copy
import json
import sys
import tempfile
import unittest
from unittest import mock
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))

import gap_trace as gt  # noqa: E402

EPISODE = {
    "type": "episode",
    "schema": 1,
    "episode": 3,
    "start_unix": 1760000000.25,
    "npc_motion": "tracked",
}
EGO = {
    "type": "entity",
    "frame": 0,
    "name": "ego",
    "kind": "ego",
    "declared": {"center": [1.5, 0.0, 0.9], "dimensions": [4.9, 1.9, 1.8]},
    "origin_offset": [1.5, 0.0, 0.0],
    "actor_id": 211,
    "blueprint": "vehicle.lincoln.mkz_2020",
    "blueprint_box": {"location": [0.0, 0.0, 0.75], "extent": [2.45, 0.95, 0.75]},
}
TRUCK = {
    "type": "entity",
    "frame": 0,
    "name": "truck",
    "kind": "vehicle",
    "declared": {"center": [4.0, 0.0, 1.5], "dimensions": [12.0, 2.5, 3.0]},
    "origin_offset": [4.0, 0.0, 0.0],
    "actor_id": 212,
    "blueprint": "vehicle.tesla.model3",
    "blueprint_box": {"location": [0.0, 0.0, 0.72], "extent": [2.35, 1.05, 0.72]},
}
BARRIER = {
    "type": "entity",
    "frame": 1,
    "name": "barrier",
    "kind": "misc_object",
    "declared": {"center": [0.0, 0.0, 0.5], "dimensions": [1.21, 0.37, 1.0]},
    "origin_offset": [0.0, 0.0, 1.5707963267948966],
    "actor_id": 213,
    "blueprint": "static.prop.streetbarrier",
    "blueprint_box": None,
}
FRAME0 = {
    "type": "frame",
    "frame": 0,
    "sim_time": 0.0,
    "entities": {
        "ego": {
            "ssv2": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "carla": [1.5, 0.0, 0.02, 0.0, 0.0, 0.0],
            "velocity": [0.0, 0.0, 0.0],
            "flags": ["spawn"],
        },
        "truck": {
            "ssv2": [20.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "carla": [24.0, 0.0, 0.03, 0.0, 0.0, 0.0],
            "velocity": [0.0, 0.0, 0.0],
            "flags": ["spawn"],
        },
    },
}
FRAME1 = {
    "type": "frame",
    "frame": 1,
    "sim_time": 0.05,
    "entities": {
        "ego": {
            "ssv2": [0.1, 0.0, 0.0, 0.0, 0.0, 0.0],
            "carla": [1.6, 0.0, 0.02, 0.0, 0.0, 0.0],
            "velocity": [2.0, 0.0, 0.0],
        },
        "truck": {
            "ssv2": [20.2, 0.0, 0.0, 0.0, 0.0, 0.0],
            "carla": [24.2, 0.0, 0.03, 0.0, 0.0, 0.0],
            "velocity": [4.0, 0.0, 0.0],
            "flags": ["contact_hold"],
        },
        "barrier": {
            "ssv2": [30.0, 3.0, 0.0, 0.0, 0.0, 0.3],
            "carla": None,
            "velocity": None,
            "flags": ["spawn"],
        },
    },
}
CONTACT_NPC = {
    "type": "contact",
    "frame": 1,
    "carla_frame": 5021,
    "sim_time": 0.05,
    "ego_id": 211,
    "other_id": 212,
    "name": "truck",
    "other_type": "vehicle.tesla.model3",
    "other_kind": "vehicle",
    "impulse": 812.5,
}
CONTACT_STATIC = {
    "type": "contact",
    "frame": 1,
    "carla_frame": 5021,
    "sim_time": 0.05,
    "ego_id": 211,
    "other_id": None,
    "name": None,
    "other_type": "static.pole",
    "other_kind": "static",
    "impulse": 30.0,
}
END = {
    "type": "end",
    "frame": 1,
    "sim_time": 0.05,
    "frames": 2,
    "dropped_frames": 0,
    "complete": True,
}

SAMPLE = [EPISODE, EGO, TRUCK, FRAME0, BARRIER, FRAME1, CONTACT_NPC, CONTACT_STATIC, END]


def lines(records):
    return [json.dumps(r) for r in records]


class ValidTrace(unittest.TestCase):
    def test_loads_typed_records(self):
        trace = gt.load_trace(lines(SAMPLE))
        self.assertIsInstance(trace.episode, gt.Episode)
        self.assertEqual(trace.episode.schema, 1)
        self.assertEqual(trace.episode.npc_motion, "tracked")
        self.assertEqual(list(trace.entities), ["ego", "truck", "barrier"])
        truck = trace.entities["truck"]
        self.assertIsInstance(truck, gt.EntityHeader)
        self.assertEqual(truck.kind, "vehicle")
        self.assertEqual(truck.declared.dimensions, (12.0, 2.5, 3.0))
        self.assertEqual(truck.origin_offset, gt.OriginOffset(4.0, 0.0, 0.0))
        self.assertEqual(truck.asset_box.extent, (2.35, 1.05, 0.72))
        self.assertIsNone(trace.entities["barrier"].asset_box)
        self.assertEqual([f.frame for f in trace.frames], [0, 1])
        ego0 = trace.frames[0].entities["ego"]
        self.assertIsInstance(ego0.ssv2, gt.Pose6)
        self.assertEqual(ego0.sim_pose.x, 1.5)
        self.assertTrue(ego0.spawn)
        self.assertFalse(ego0.contact_hold)
        truck1 = trace.frames[1].entities["truck"]
        self.assertTrue(truck1.contact_hold)
        self.assertEqual(truck1.velocity, (4.0, 0.0, 0.0))
        self.assertIsNone(trace.frames[1].entities["barrier"].sim_pose)
        self.assertEqual(len(trace.contacts), 2)
        self.assertEqual(trace.contacts[1].other_kind, "static")
        self.assertIsNone(trace.contacts[1].other_id)
        self.assertEqual(trace.end.dropped_frames, 0)

    def test_round_trips(self):
        trace = gt.load_trace(lines(SAMPLE))
        out = [gt.to_json(r, trace.episode.schema) for r in trace.records()]
        self.assertEqual(out, [json.loads(line) for line in lines(SAMPLE)])
        self.assertEqual(gt.load_trace(gt.dumps(trace).splitlines()), trace)

    def test_kinematic_flag(self):
        # Roadmap 032: a tracked NPC handed to kinematic after a blocked snap. Added under
        # schema 1 -- traces without it still read (SAMPLE has none).
        trace = gt.load_trace(
            mutate(5, lambda r: r["entities"]["truck"].update(flags=["kinematic"])))
        truck = trace.frames[1].entities["truck"]
        self.assertTrue(truck.kinematic)
        self.assertFalse(truck.contact_hold)
        self.assertFalse(trace.frames[1].entities["ego"].kinematic)
        self.assertEqual(gt.load_trace(gt.dumps(trace).splitlines()), trace)

    def test_subject_marks_a_contact_an_npc_sensor_saw(self):
        # Roadmap 032 step 5: a tracked NPC's own collision sensor. Added under schema 1 --
        # a line without `subject` is the ego's (SAMPLE has none), and writes back without it.
        trace = gt.load_trace(mutate(7, lambda r: r.update(subject="truck")))
        self.assertEqual(trace.contacts[1].subject, "truck")
        self.assertIsNone(trace.contacts[0].subject)
        self.assertEqual(gt.load_trace(gt.dumps(trace).splitlines()), trace)
        self.assertNotIn("subject", gt.to_json(trace.contacts[0], 1))
        # null reads as absent.
        trace = gt.load_trace(mutate(7, lambda r: r.update(subject=None)))
        self.assertIsNone(trace.contacts[1].subject)

    def test_carla_frame_of_a_frame_line(self):
        # Roadmap 032 N2: the CARLA frame of the snapshot behind a frame line, so a contact's
        # carla_frame can be checked against its label. Optional under schema 1 (SAMPLE has
        # none), and written back only when present.
        self.assertIsNone(gt.load_trace(lines(SAMPLE)).frames[1].sim_frame)
        trace = gt.load_trace(mutate(5, lambda r: r.update(carla_frame=5021)))
        self.assertEqual(trace.frames[1].sim_frame, 5021)
        self.assertEqual(gt.to_json(trace.frames[1], 1)["carla_frame"], 5021)
        self.assertNotIn("carla_frame", gt.to_json(trace.frames[0], 1))
        self.assertEqual(gt.load_trace(gt.dumps(trace).splitlines()), trace)

    def test_omitted_flags_are_empty(self):
        trace = gt.load_trace(lines(SAMPLE))
        self.assertEqual(trace.frames[1].entities["ego"].flags, ())

    def test_reads_a_file_and_skips_blank_lines(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "t.jsonl"
            path.write_text("\n".join(lines(SAMPLE)) + "\n\n")
            trace = gt.load_trace(path)
        self.assertEqual(trace.end.frames, 2)

    def test_iter_records_streams_in_order(self):
        kinds = [type(r).__name__ for r in gt.iter_records(lines(SAMPLE))]
        self.assertEqual(
            kinds,
            ["Episode", "EntityHeader", "EntityHeader", "Frame", "EntityHeader", "Frame",
             "Contact", "Contact", "End"],
        )

    def test_missing_end_is_allowed_when_asked(self):
        trace = gt.load_trace(lines(SAMPLE[:-1]), require_end=False)
        self.assertIsNone(trace.end)

    def test_respawn_replaces_the_header(self):
        again = dict(TRUCK, frame=1, actor_id=250)
        trace = gt.load_trace(lines([EPISODE, EGO, TRUCK, FRAME0, again, END]))
        self.assertEqual(trace.entities["truck"].sim_id, 250)
        # Schema 1 has no index: an entity's is its header's position.
        self.assertEqual(trace.entities["truck"].index, 2)


def mutate(index, change):
    """SAMPLE with record `index` changed by `change(record)`; returns the JSON lines."""
    records = copy.deepcopy(SAMPLE)
    change(records[index])
    return lines(records)


class MalformedTrace(unittest.TestCase):
    def assertTraceError(self, text_lines, line, field=None, **kw):
        with self.assertRaises(gt.TraceError) as cm:
            gt.load_trace(text_lines, **kw)
        err = cm.exception
        self.assertEqual(err.line, line, str(err))
        self.assertIn(f"line {line}", str(err))
        if field is not None:
            self.assertEqual(err.field, field, str(err))
            self.assertIn(field, str(err))
        return err

    def test_not_json(self):
        text = lines(SAMPLE)
        text[3] = '{"type": "frame", "frame": 0,'
        self.assertTraceError(text, 4)

    def test_not_an_object(self):
        text = lines(SAMPLE)
        text[2] = "[1, 2]"
        self.assertTraceError(text, 3)

    def test_unknown_type(self):
        self.assertTraceError(mutate(2, lambda r: r.update(type="entiti")), 3, "type")

    def test_first_line_is_not_episode(self):
        self.assertTraceError(lines(SAMPLE[1:]), 1, "type")

    def test_unsupported_schema(self):
        # the first schema this reader does not read (4 is K9f-a's)
        err = self.assertTraceError(mutate(0, lambda r: r.update(schema=5)), 1, "schema")
        self.assertIn("5", str(err))

    def test_second_episode(self):
        text = lines(SAMPLE)
        text.insert(3, json.dumps(EPISODE))
        self.assertTraceError(text, 4, "type")

    def test_missing_field(self):
        self.assertTraceError(mutate(1, lambda r: r.pop("actor_id")), 2, "actor_id")

    def test_wrong_type(self):
        self.assertTraceError(mutate(1, lambda r: r.update(actor_id="211")), 2, "actor_id")

    def test_bool_is_not_a_number(self):
        self.assertTraceError(mutate(6, lambda r: r.update(impulse=True)), 7, "impulse")

    def test_not_finite(self):
        text = lines(SAMPLE)
        text[6] = text[6].replace("812.5", "NaN")
        self.assertTraceError(text, 7, "impulse")

    def test_unknown_kind(self):
        self.assertTraceError(mutate(2, lambda r: r.update(kind="truck")), 3, "kind")

    def test_bad_vector_length(self):
        self.assertTraceError(
            mutate(2, lambda r: r["declared"].update(dimensions=[12.0, 2.5])),
            3,
            "declared.dimensions",
        )

    def test_negative_dimension(self):
        self.assertTraceError(
            mutate(2, lambda r: r["blueprint_box"].update(extent=[2.35, -1.05, 0.72])),
            3,
            "blueprint_box.extent[1]",
        )

    def test_bad_pose_in_frame(self):
        self.assertTraceError(
            mutate(5, lambda r: r["entities"]["truck"].update(ssv2=[20.2, 0.0, 0.0])),
            6,
            "entities.truck.ssv2",
        )

    def test_carla_without_velocity(self):
        self.assertTraceError(
            mutate(5, lambda r: r["entities"]["truck"].update(velocity=None)),
            6,
            "entities.truck.velocity",
        )

    def test_unknown_flag(self):
        self.assertTraceError(
            mutate(5, lambda r: r["entities"]["truck"].update(flags=["hold"])),
            6,
            "entities.truck.flags",
        )

    def test_undeclared_entity_in_frame(self):
        self.assertTraceError(
            mutate(3, lambda r: r["entities"].update(ghost=r["entities"]["ego"])),
            4,
            "entities.ghost",
        )

    def test_frames_go_backwards(self):
        self.assertTraceError(mutate(5, lambda r: r.update(frame=0)), 6, "frame")

    def test_unknown_contact_kind(self):
        self.assertTraceError(mutate(6, lambda r: r.update(other_kind="wall")), 7, "other_kind")

    def test_static_contact_with_actor_id(self):
        self.assertTraceError(mutate(7, lambda r: r.update(other_id=99)), 8, "other_id")

    def test_carla_frame_must_be_a_frame_number(self):
        self.assertTraceError(mutate(5, lambda r: r.update(carla_frame=-1)), 6, "carla_frame")
        self.assertTraceError(mutate(5, lambda r: r.update(carla_frame="x")), 6, "carla_frame")

    def test_subject_must_be_a_name(self):
        self.assertTraceError(mutate(7, lambda r: r.update(subject=5)), 8, "subject")
        self.assertTraceError(mutate(7, lambda r: r.update(subject="")), 8, "subject")

    def test_negative_impulse(self):
        self.assertTraceError(mutate(6, lambda r: r.update(impulse=-1.0)), 7, "impulse")

    def test_negative_dropped_frames(self):
        self.assertTraceError(mutate(8, lambda r: r.update(dropped_frames=-1)), 9, "dropped_frames")

    def test_record_after_end(self):
        text = lines(SAMPLE) + [json.dumps(CONTACT_NPC)]
        self.assertTraceError(text, 10, "type")

    def test_missing_end(self):
        # Reported at the line after the last one: where the end record should be.
        self.assertTraceError(lines(SAMPLE[:-1]), 9, "type")

    def test_empty(self):
        self.assertTraceError([], 1, "type")

    def test_error_names_the_file(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "bad.jsonl"
            path.write_text("\n".join(mutate(1, lambda r: r.pop("kind"))) + "\n")
            with self.assertRaises(gt.TraceError) as cm:
                gt.load_trace(path)
        self.assertIn("bad.jsonl line 2", str(cm.exception))



if __name__ == "__main__":
    unittest.main()


# --- schema 2 (docs/design/truth-stream.md): the same trace, neutral names and additions ---

RENAME = {"carla": "sim_pose", "carla_frame": "sim_frame", "actor_id": "sim_id",
          "blueprint": "asset", "blueprint_box": "asset_box"}


def to_v2(records):
    """SAMPLE as the bridge writes it at schema 2."""
    out, index = [], 0
    for r in copy.deepcopy(records):
        r = {RENAME.get(k, k): v for k, v in r.items()}
        if r["type"] == "episode":
            r.update(schema=2, map="Town01", step_time=0.05)
        elif r["type"] == "entity":
            r.update(index=index, role="ego" if r["kind"] == "ego" else "scenario",
                     subtype="car")
            index += 1
        elif r["type"] == "frame":
            r["sim_time_ns"] = 1_000_000_000_000 + round(r["sim_time"] * 1e9)
            r["wall_ns"] = round(r["sim_time"] * 1e9) + 2_000_000   # 2 ms behind
            r["npc_logic_started"] = r["frame"] > 1
            for name, e in r["entities"].items():
                e["sim_pose"] = e.pop("carla")
                moving = e["sim_pose"] is not None
                e["angular_velocity"] = [0.0, 0.0, 0.1] if moving else None
                e["velocity_source"] = "measured" if moving else None
                if name == "ego" and moving:   # 092 K2.4: the command it ran, a frame old
                    e["command"] = {"stamp_ns": r["sim_time_ns"] - 50_000_000,
                                    "acceleration": 1.0, "velocity": 3.0, "tire_angle": 0.0,
                                    "gear": 2, "arrived": 1}
        out.append(r)
    return out


SAMPLE2 = to_v2(SAMPLE)
SIGNAL = {"type": "signal", "frame": 1, "sim_time_ns": 1_000_050_000_000,
          "opendrive_id": "12", "colour": "red"}


class SchemaTwo(unittest.TestCase):
    def test_reads_neutral_names_and_additions(self):
        trace = gt.load_trace(lines(SAMPLE2[:-1] + [SIGNAL, SAMPLE2[-1]]))
        self.assertEqual(trace.episode.schema, 2)
        self.assertEqual((trace.episode.map, trace.episode.step_time), ("Town01", 0.05))
        truck = trace.entities["truck"]
        self.assertEqual((truck.sim_id, truck.asset, truck.index, truck.role, truck.subtype),
                         (212, "vehicle.tesla.model3", 1, "scenario", "car"))
        self.assertEqual(truck.asset_box.extent, (2.35, 1.05, 0.72))
        ego0 = trace.frames[0].entities["ego"]
        self.assertEqual(ego0.sim_pose.x, 1.5)
        self.assertEqual(ego0.angular_velocity, (0.0, 0.0, 0.1))
        self.assertEqual(ego0.velocity_source, "measured")
        self.assertEqual((ego0.command.arrived, ego0.command.acceleration), (1, 1.0))
        self.assertEqual(trace.frames[0].sim_time_ns - ego0.command.stamp_ns, 50_000_000)
        self.assertIsNone(trace.frames[0].entities["truck"].command)
        barrier = trace.frames[1].entities["barrier"]
        self.assertIsNone(barrier.sim_pose)
        self.assertIsNone(barrier.velocity_source)
        self.assertEqual(trace.frames[1].sim_time_ns, 1_000_050_000_000)
        self.assertEqual(trace.frames[1].wall_ns, 52_000_000)
        self.assertEqual([f.npc_logic_started for f in trace.frames],
                         [f["frame"] > 1 for f in SAMPLE2 if f["type"] == "frame"])
        self.assertEqual(trace.contacts[0].sim_frame, 5021)
        self.assertEqual(trace.signals, [gt.Signal(1, 1_000_050_000_000, "12", "red")])

    def test_a_malformed_command_is_refused(self):
        bad = copy.deepcopy(SAMPLE2)
        f = next(r for r in bad if r["type"] == "frame")
        del f["entities"]["ego"]["command"]["arrived"]
        with self.assertRaisesRegex(gt.TraceError, "entities.ego.command"):
            gt.load_trace(lines(bad))

    def test_round_trips(self):
        trace = gt.load_trace(lines(SAMPLE2))
        self.assertEqual([gt.to_json(r) for r in trace.records()], SAMPLE2)
        self.assertEqual(gt.load_trace(gt.dumps(trace).splitlines()), trace)

    def test_same_trace_either_schema(self):
        one, two = gt.load_trace(lines(SAMPLE)), gt.load_trace(lines(SAMPLE2))
        self.assertEqual([f.entities["truck"].sim_pose for f in one.frames],
                         [f.entities["truck"].sim_pose for f in two.frames])
        self.assertEqual([h.sim_id for h in one.headers], [h.sim_id for h in two.headers])

    def test_schema_1_names_are_refused_in_schema_2(self):
        bad = copy.deepcopy(SAMPLE2)
        bad[1]["actor_id"] = bad[1].pop("sim_id")
        with self.assertRaises(gt.TraceError) as e:
            gt.load_trace(lines(bad))
        self.assertEqual(e.exception.field, "sim_id")

    def test_knob_lines_read_and_round_trip(self):
        """092 K9: a knob profile's line per frame, its read-back null before the first."""
        k0 = {"type": "knob", "frame": 1, "sim_time_ns": 1_000_050_000_000, "knob": "visibility",
              "commanded": 1000.0, "applied": None, "sent": True}
        k1 = dict(k0, frame=2, sim_time_ns=1_000_100_000_000, commanded=990.0, applied=1000.0,
                  sent=False)
        trace = gt.load_trace(lines(SAMPLE2[:-1] + [k0, k1, SAMPLE2[-1]]))
        self.assertEqual(trace.knobs, [gt.Knob(1, 1_000_050_000_000, "visibility", 1000.0, None,
                                               True),
                                       gt.Knob(2, 1_000_100_000_000, "visibility", 990.0,
                                               1000.0, False)])
        self.assertEqual(gt.load_trace(gt.dumps(trace).splitlines()), trace)
        bad = dict(k1, applied="most")
        with self.assertRaises(gt.TraceError) as e:
            gt.load_trace(lines(SAMPLE2[:-1] + [bad, SAMPLE2[-1]]))
        self.assertEqual(e.exception.field, "applied")
        with self.assertRaises(gt.TraceError):        # schema 1 has none
            gt.load_trace(lines(SAMPLE[:-1] + [k0, SAMPLE[-1]]))

    def test_issue_161_a_knob_line_read_after_the_step_is_marked(self):
        """Issue 161: `after_step` is read when present and false when absent; a line written
        without it is the line as before; an unknown key is ignored, which is how a reader that
        predates `after_step` reads a marked line."""
        k0 = {"type": "knob", "frame": 1, "sim_time_ns": 1_000_050_000_000, "knob": "visibility",
              "commanded": 500.0, "applied": None, "sent": True}
        k1 = dict(k0, frame=2, sim_time_ns=1_000_100_000_000, applied=500.0, sent=False,
                  after_step=True)
        trace = gt.load_trace(lines(SAMPLE2[:-1] + [k0, k1, SAMPLE2[-1]]))
        self.assertEqual([k.after_step for k in trace.knobs], [False, True])
        self.assertEqual(trace.knobs[1].applied, 500.0)
        dumped = [json.loads(x) for x in gt.dumps(trace).splitlines() if '"knob"' in x]
        self.assertEqual(dumped, [k0, k1])          # absent when false, as before
        self.assertEqual(gt.load_trace(gt.dumps(trace).splitlines()), trace)
        bad = dict(k1, after_step="yes")
        with self.assertRaises(gt.TraceError) as e:
            gt.load_trace(lines(SAMPLE2[:-1] + [bad, SAMPLE2[-1]]))
        self.assertEqual(e.exception.field, "after_step")
        # a key the reader does not know is ignored: an older reader reads k1 as it read k0
        later = gt.load_trace(lines(SAMPLE2[:-1] + [dict(k0, some_later_key=1), SAMPLE2[-1]]))
        self.assertEqual(later.knobs, [gt.Knob(1, 1_000_050_000_000, "visibility", 500.0, None,
                                               True)])

    def test_a_signal_in_schema_1_is_unknown(self):
        with self.assertRaises(gt.TraceError) as e:
            gt.load_trace(lines(SAMPLE[:-1] + [SIGNAL, SAMPLE[-1]]))
        self.assertEqual(e.exception.field, "type")

    def test_velocity_source_is_a_closed_set(self):
        bad = copy.deepcopy(SAMPLE2)
        bad[3]["entities"]["ego"]["velocity_source"] = "guessed"
        with self.assertRaises(gt.TraceError):
            gt.load_trace(lines(bad))

    def test_role_is_a_closed_set(self):
        bad = copy.deepcopy(SAMPLE2)
        bad[1]["role"] = "npc"
        with self.assertRaises(gt.TraceError):
            gt.load_trace(lines(bad))

# --- schema 3 (roadmap 092 K12): the role `model` and a commanded entity's cmd_frame ---------

def to_v3(records):
    """SAMPLE2 at schema 3, the truck commanded by a behaviour model (lag 1)."""
    out = copy.deepcopy(records)
    for r in out:
        if r["type"] == "episode":
            r["schema"] = 3
        elif r["type"] == "entity" and r["name"] == "truck":
            r["role"] = "model"
        elif r["type"] == "frame":
            r["commands"] = {"unknown_entity": 0, "gate_misses": r["frame"] // 2, "malformed": 1,
                             "stale": r["frame"] % 2, "foreign": 0, "owner_changes": 0}
            if "truck" in r["entities"]:
                r["entities"]["truck"]["cmd_frame"] = max(r["frame"] - 1, 0)   # 0: none yet
    return out


SAMPLE3 = to_v3(SAMPLE2)


class SchemaThree(unittest.TestCase):
    def test_reads_the_model_role_and_cmd_frame(self):
        trace = gt.load_trace(lines(SAMPLE3))
        self.assertEqual(trace.episode.schema, 3)
        self.assertEqual(trace.entities["truck"].role, "model")
        frames = [f for f in trace.frames if "truck" in f.entities]
        self.assertTrue(frames)
        for f in frames:
            self.assertEqual(f.entities["truck"].cmd_frame, max(f.frame - 1, 0))
            self.assertIsNone(f.entities["ego"].cmd_frame)

    def test_reads_the_command_counts(self):
        trace = gt.load_trace(lines(SAMPLE3))
        for f in trace.frames:
            self.assertEqual(f.commands, gt.CommandCounts(0, f.frame // 2, 1, f.frame % 2, 0, 0))

    def test_command_counts_without_stale_read_it_as_0(self):
        # stale is additive within schema 3: files written before it lack it
        old = copy.deepcopy(SAMPLE3)
        for r in old:
            if r["type"] == "frame":
                del r["commands"]["stale"]
        trace = gt.load_trace(lines(old))
        self.assertTrue(all(f.commands.stale == 0 for f in trace.frames))

    def test_command_counts_read_foreign_and_owner_changes(self):
        # scensim #178: the gate counts commands refused as foreign and owner changes;
        # additive within schema 3, so a file without them reads 0
        new = copy.deepcopy(SAMPLE3)
        for r in new:
            if r["type"] == "frame":
                r["commands"] |= {"foreign": r["frame"], "owner_changes": 1}
        trace = gt.load_trace(lines(new))
        for f in trace.frames:
            self.assertEqual((f.commands.foreign, f.commands.owner_changes), (f.frame, 1))
        old = copy.deepcopy(SAMPLE3)
        for r in old:
            if r["type"] == "frame":
                del r["commands"]["foreign"], r["commands"]["owner_changes"]
        trace = gt.load_trace(lines(old))
        self.assertTrue(all((f.commands.foreign, f.commands.owner_changes) == (0, 0)
                            for f in trace.frames))

    def test_an_unknown_command_count_is_refused(self):
        bad = copy.deepcopy(SAMPLE3)
        next(r for r in bad if r["type"] == "frame")["commands"]["late"] = 1
        with self.assertRaisesRegex(gt.TraceError, "commands"):
            gt.load_trace(lines(bad))

    def test_malformed_command_counts_are_refused(self):
        bad = copy.deepcopy(SAMPLE3)
        f = next(r for r in bad if r["type"] == "frame")
        del f["commands"]["malformed"]
        with self.assertRaisesRegex(gt.TraceError, "commands"):
            gt.load_trace(lines(bad))

    def test_older_schemas_have_no_cmd_frame(self):
        for sample in (SAMPLE, SAMPLE2):
            trace = gt.load_trace(lines(sample))
            self.assertTrue(all(s.cmd_frame is None
                                for f in trace.frames for s in f.entities.values()))

    def test_round_trips(self):
        trace = gt.load_trace(lines(SAMPLE3))
        self.assertEqual([gt.to_json(r) for r in trace.records()], SAMPLE3)
        self.assertEqual(gt.load_trace(gt.dumps(trace).splitlines()), trace)

    def test_the_model_role_is_schema_3s(self):
        bad = copy.deepcopy(SAMPLE3)
        bad[0]["schema"] = 2
        with self.assertRaisesRegex(gt.TraceError, "role"):
            gt.load_trace(lines(bad))

    def test_a_physics_vehicles_control_is_read_and_written_back(self):
        # issue 135: optional within schema 3, raw; absent where the simulator reports none
        with_c = copy.deepcopy(SAMPLE3)
        for r in with_c:
            if r["type"] == "frame" and r["entities"]["ego"]["sim_pose"] is not None:
                r["entities"]["ego"]["control"] = {
                    "throttle": 0.25, "brake": 0.0, "steer": -0.5, "hand_brake": False,
                    "reverse": False, "manual_gear_shift": False, "gear": 0}
        trace = gt.load_trace(lines(with_c))
        got = [f.entities["ego"].control for f in trace.frames
               if f.entities["ego"].sim_pose is not None]
        self.assertTrue(got)
        self.assertEqual(set(got), {gt.AppliedControl(0.25, 0.0, -0.5, False, False, False, 0)})
        self.assertTrue(all(s.control is None for f in trace.frames
                            for n, s in f.entities.items() if n != "ego"))
        self.assertEqual([gt.to_json(r) for r in trace.records()], with_c)
        # a file without it reads as before
        self.assertTrue(all(s.control is None for f in gt.load_trace(lines(SAMPLE3)).frames
                            for s in f.entities.values()))

    def test_a_malformed_control_is_refused(self):
        for bad_control, field in (({"throttle": 0.1}, "entities.ego.control"),
                                   ({"throttle": 0.1, "brake": 0.0, "steer": 0.0,
                                     "hand_brake": 0, "reverse": False,
                                     "manual_gear_shift": False, "gear": 0},
                                    "entities.ego.control.hand_brake"),
                                   ({"throttle": "x", "brake": 0.0, "steer": 0.0,
                                     "hand_brake": False, "reverse": False,
                                     "manual_gear_shift": False, "gear": 0},
                                    "entities.ego.control.throttle")):
            bad = copy.deepcopy(SAMPLE3)
            f = next(r for r in bad if r["type"] == "frame"
                     and r["entities"]["ego"]["sim_pose"] is not None)
            f["entities"]["ego"]["control"] = bad_control
            with self.assertRaisesRegex(gt.TraceError, field):
                gt.load_trace(lines(bad))

    def test_tick_stamps_and_the_boot_id_are_read_and_written_back(self):
        # issue 135 step 3: optional within schema 3; absent where the server does not stamp
        stamped = copy.deepcopy(SAMPLE3)
        stamped[0]["world_boot_id"] = "6a1f0c2e-1b7d-4c55-9a43-0d2b8e9f1a77"
        for r in stamped:
            if r["type"] == "frame":
                r["tick_mono_ns"] = 5_000_000_000 + r["frame"] * 50_000_000
                r["tick_return_mono_ns"] = r["tick_mono_ns"] + 900_000
        trace = gt.load_trace(lines(stamped))
        self.assertEqual(trace.episode.world_boot_id, "6a1f0c2e-1b7d-4c55-9a43-0d2b8e9f1a77")
        for f in trace.frames:
            self.assertEqual(f.tick_mono_ns, 5_000_000_000 + f.frame * 50_000_000)
            self.assertEqual(f.tick_return_mono_ns - f.tick_mono_ns, 900_000)
        self.assertEqual([gt.to_json(r) for r in trace.records()], stamped)
        plain = gt.load_trace(lines(SAMPLE3))
        self.assertIsNone(plain.episode.world_boot_id)
        self.assertTrue(all(f.tick_mono_ns is None and f.tick_return_mono_ns is None
                            for f in plain.frames))

    def test_a_malformed_tick_stamp_is_refused(self):
        bad = copy.deepcopy(SAMPLE3)
        next(r for r in bad if r["type"] == "frame")["tick_mono_ns"] = "soon"
        with self.assertRaisesRegex(gt.TraceError, "tick_mono_ns"):
            gt.load_trace(lines(bad))

    def test_a_negative_cmd_frame_is_refused(self):
        bad = copy.deepcopy(SAMPLE3)
        f = next(r for r in bad if r["type"] == "frame" and "truck" in r["entities"])
        f["entities"]["truck"]["cmd_frame"] = -1
        with self.assertRaisesRegex(gt.TraceError, "entities.truck.cmd_frame"):
            gt.load_trace(lines(bad))


# --- schema 4 (roadmap 092 K9f-a): the road_condition record -------------------------------

ROAD = {"type": "road_condition", "frame": 1, "sim_time_ns": 1_000_050_000_000,
        "sent": {"friction_scale_factor": 1.0, "wetness": "dry",
                 "properties": {"scensim.zone.ice_at_goal.class": "ice"}},
        "applied": {"friction_scale_factor": 1.0, "wetness": "dry",
                    "zones": {"ice_at_goal": {"surface_class": "ice", "wetness": "dry",
                                              "water_depth": None, "mu": 0.265}}}}


def to_v4(records, extra=()):
    """SAMPLE3 at schema 4, with `extra` records before the end."""
    out = copy.deepcopy(records)
    for r in out:
        if r["type"] == "episode":
            r["schema"] = 4
    return out[:-1] + [copy.deepcopy(x) for x in extra] + out[-1:]


class Schema4Test(unittest.TestCase):
    """092 K9f-a: the road_condition record comes with schema 4; the record types are a closed
    set per schema, so a reader from before refuses a schema 4 file by its number."""

    def test_the_record_reads_with_its_zones_and_after_step(self):
        marked = dict(ROAD, frame=2, sim_time_ns=1_000_100_000_000, after_step=True)
        trace = gt.load_trace(lines(to_v4(SAMPLE3, [ROAD, marked])))
        self.assertEqual(trace.episode.schema, 4)
        a, b = trace.road_conditions
        self.assertFalse(a.after_step)
        self.assertTrue(b.after_step)
        self.assertEqual(a.sent["properties"], {"scensim.zone.ice_at_goal.class": "ice"})
        z = a.applied["zones"]["ice_at_goal"]
        self.assertEqual((z.surface_class, z.wetness, z.water_depth, z.mu),
                         ("ice", "dry", None, 0.265))
        # round trip, the mark absent when false
        self.assertEqual(gt.load_trace(gt.dumps(trace).splitlines()), trace)
        dumped = [json.loads(x) for x in gt.dumps(trace).splitlines() if '"road_condition"' in x]
        self.assertEqual(dumped, [ROAD, marked])
        # no read-back (a server without one): applied null
        none = gt.load_trace(lines(to_v4(SAMPLE3, [dict(ROAD, applied=None)])))
        self.assertIsNone(none.road_conditions[0].applied)

    def test_the_read_back_may_name_the_surface_map_in_use(self):
        """scensim #30: a server with SURFACE_MAP_APPLIED names the surface map in use in its
        read-back ("" for the map's own); one without leaves the field out, as before."""
        named = copy.deepcopy(ROAD)
        named["applied"]["surface_map"] = "mud"
        own = copy.deepcopy(ROAD)
        own["applied"]["surface_map"] = ""
        trace = gt.load_trace(lines(to_v4(SAMPLE3, [named, own, ROAD])))
        a, b, c = trace.road_conditions
        self.assertEqual(a.applied["surface_map"], "mud")
        self.assertEqual(b.applied["surface_map"], "")
        self.assertNotIn("surface_map", c.applied)
        dumped = [json.loads(x) for x in gt.dumps(trace).splitlines() if '"road_condition"' in x]
        self.assertEqual(dumped, [named, own, ROAD])
        bad = copy.deepcopy(ROAD)
        bad["applied"]["surface_map"] = 3
        with self.assertRaises(gt.TraceError) as e:
            gt.load_trace(lines(to_v4(SAMPLE3, [bad])))
        self.assertEqual(e.exception.field, "applied.surface_map")

    def test_a_reader_of_schemas_1_to_3_refuses_a_schema_4_file_by_its_number(self):
        old = (1, 2, 3)
        with mock.patch.object(gt, "SCHEMAS", old):
            with self.assertRaises(gt.TraceError) as e:
                gt.load_trace(lines(to_v4(SAMPLE3)))
        self.assertEqual(e.exception.field, "schema")
        self.assertIn("unsupported schema 4", str(e.exception))
        self.assertEqual(e.exception.line, 1)        # at the first line

    def test_the_reader_reads_schemas_1_to_4(self):
        self.assertEqual(gt.SCHEMAS, (1, 2, 3, 4))
        for records, schema in ((SAMPLE, 1), (SAMPLE2, 2), (SAMPLE3, 3), (to_v4(SAMPLE3), 4)):
            self.assertEqual(gt.load_trace(lines(records)).episode.schema, schema)

    def test_road_condition_in_a_schema_3_file_is_unknown(self):
        bad = SAMPLE3[:-1] + [ROAD] + SAMPLE3[-1:]
        with self.assertRaises(gt.TraceError) as e:
            gt.load_trace(lines(bad))
        self.assertEqual(e.exception.field, "type")
        self.assertIn("unknown record type 'road_condition'", str(e.exception))

    def test_a_malformed_road_condition_is_refused_by_field(self):
        bad = copy.deepcopy(ROAD)
        bad["applied"]["zones"]["ice_at_goal"]["mu"] = "low"
        with self.assertRaises(gt.TraceError) as e:
            gt.load_trace(lines(to_v4(SAMPLE3, [bad])))
        self.assertEqual(e.exception.field, "applied.zones.ice_at_goal.mu")
