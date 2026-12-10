# K2.3: FollowTrajectoryAction in torch

Taken by scensim 243 on 2026-12-10, from 241's K2.3 survey: `trajectories.py` read its slots
on the host each step, "the accepted cost until its torch form". The design is in
batch-executor.md section 18.

- Part (a), this PR: the torch rows (`follow_trajectory_torch.py`), the three engines
  (`scalar` the default, `torch`, `torch_sync_free`), the lazy error messages, the CPU twin of
  NoHostSync, and the scalar port's distance as SSv2's libstdc++ `std::hypot`. On a world with
  lanelets the torch engines still read the host for the lanelet distance and an action's
  start: k23_follow_trajectory is not sync-free yet.
- Part (b), after 241's `route_through` (#282) lands: the lanelet match and SSv2's distance
  along the lanelets in torch, so a run on a lanelet map starts and steps an action without a
  host read.
- Pending on a GPU (#283, in 241's gpu1 queue): `test_device.NoHostSync` with an action on CUDA, and `torch` against
  `torch_sync_free` from N = 2 to 4096.
- Follow-up: tighter loop bounds for `torch_sync_free` (the rows' speeds read at each check,
  bounded by the acceleration limits until the next); its CPU cost is the bounds'.
