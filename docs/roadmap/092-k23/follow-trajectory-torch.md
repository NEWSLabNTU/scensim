# K2.3: FollowTrajectoryAction in torch

Taken by scensim 243 on 2026-12-10, from 241's K2.3 survey: `trajectories.py` read its slots
on the host each step, "the accepted cost until its torch form". The design is in
batch-executor.md section 18.

- Part (a), this PR: the torch rows (`follow_trajectory_torch.py`), the three engines
  (`scalar` the default, `torch`, `torch_sync_free`), the lazy error messages, the CPU twin of
  NoHostSync, and the scalar port's distance as SSv2's libstdc++ `std::hypot`. On a world with
  lanelets the torch engines still read the host for the lanelet distance and an action's
  start: k23_follow_trajectory is not sync-free yet.
- Part (a) landed as #284 (main 1ebbcce0, 2026-12-11).
- Part (b), built 2026-12-11 on 1ebbcce0: the lanelet match and SSv2's distance along the
  lanelets in torch (`lanelet_distance_torch.py`), bit for bit the scalar port's, so a run on a
  lanelet map starts and steps an action without a host read (k23_follow_trajectory on Town01
  under the guard). Landed as #285.
- SSv2's math for the last hypot and the offset (the user's ruling, 2026-12-11): the scalar
  port and both engines end the lanelet distance in glibc's `hypot` (`std::hypot` of two) and
  take `LaneletWorld.lanelet_pose`'s offset as `sqrt(dx * dx + dy * dy)`, as toLaneletPose
  does, where both used Python's `math.hypot`. Replayed, k23's poses, worst errors and
  completion ticks are the same to every digit.
- Run on a GPU 2026-12-15 (#283): no sync on a lazy step with the actions on CUDA but
  `npc.running_distance`'s, after the tensors made from host values went; `torch_sync_free` is
  46 to 69 times slower than `torch` from N = 2 to 4096 (batch-executor.md section 18).
- Follow-up: tighter loop bounds for `torch_sync_free` (the rows' speeds read at each check,
  bounded by the acceleration limits until the next); its CPU cost is the bounds'.
