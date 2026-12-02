"""Hand-made truth files for tests: entity and frame lines, the episode and end lines, and
`write` (a run directory's gap_trace/). Imports no pytest (issue 258): the Isaac-Python lane's
tests use them too (test_agreement_outcome), and that lane's Python may have no pytest."""
import json


def entity(name, kind, index, offset=(0.0, 0.0, 0.0), center=(0.0, 0.0, 0.75), dims=(4.0, 2.0, 1.5)):
    return {"type": "entity", "frame": 0, "name": name, "index": index,
            "role": "ego" if kind == "ego" else "scenario", "kind": kind, "subtype": "car",
            "declared": {"center": list(center), "dimensions": list(dims)},
            "origin_offset": list(offset), "sim_id": 10 + index, "asset": "m", "asset_box": None}


def frame(n, poses):
    return {"type": "frame", "frame": n, "sim_time": 0.05 * n, "sim_time_ns": 10**12 + 5 * 10**7 * n,
            "sim_frame": 100 + n, "entities": {
                k: {"ssv2": [x, y, 0, 0, 0, yaw], "sim_pose": [x, y, 0, 0, 0, yaw],
                    "velocity": [0, 0, 0], "angular_velocity": [0, 0, 0], "velocity_source": "measured"}
                for k, (x, y, yaw) in poses.items()}}


def write(run_dir, lines, name="20261121T000000.000Z_1.jsonl"):
    d = run_dir / "gap_trace"
    d.mkdir(parents=True, exist_ok=True)
    (d / name).write_text("".join(json.dumps(x) + "\n" for x in lines))


EP = {"type": "episode", "schema": 2, "episode": 1, "start_unix": 0.0, "npc_motion": "tracked",
      "map": "Town01", "step_time": 0.05}
END = {"type": "end", "frame": 3, "sim_time": 0.15, "frames": 3, "dropped_frames": 0, "complete": True}
