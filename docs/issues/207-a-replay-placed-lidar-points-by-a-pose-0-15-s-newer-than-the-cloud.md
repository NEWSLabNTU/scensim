# 207: a replay placed lidar points by a pose 0.15 s newer than the cloud

**Status:** closed 2026-11-29 (241): not a placement defect. A placed rock stands at its
recorded station. What looked like a 0.5 m shift came from how 241's replays mapped lidar
points into the map. **Severity:** low; it moved readings, not runs. **Found:** 2026-11-28,
241, replaying R180_NH1 for the low-rock remedies (issue 180). Opened as "a placed rock
stands about 0.5 m past its recorded station" (renamed 2026-11-29).

## What was reported

fixture_c6b's road record (`road_detail.yaml`, `rocks.at`) places the 15 cm rock at
`[100.0, 2.425, 0.15, 0.1, 0]`: station u 100, offset 2.425, height 0.15 m, 10 % embedded,
fixed. The corridor's centreline has x = u. The lane check's obstacle points on the rock lay
at x 100.37 to 100.68 (median 100.50) in 241's replay of R180_NH1, and two contacts seemed to
agree, so the issue read the rock as about 0.5 m past its station (near face 100.37 against
99.83).

## The cause: the replay's pose pairing

`whererock180.py` and the replays after it mapped each concatenated cloud by the latest
`/localization/kinematic_state` received before it. That pose is stamped 0.15 s after the
cloud in every window measured. At 4.17 m/s it puts the points 0.63 m forward, less the
EKF's own along-track error there.

Mapped by the truth pose (`ego.csv`) at the cloud's own stamp, the points sit on the record
(`stamprock207.py`):

| run | object | car | near face, by the truth at the stamp | by the latest pose | placed |
|---|---|---|---|---|---|
| R180_B1 | 15 cm rock, s 100 | 4.17 m/s | 99.83 to 99.84, y 2.41 | 100.17 to 100.33 | 99.827, y 2.425 |
| B2_N1, B2_D1 | 35 cm boulder, s 400 | standing | 399.55 | 399.28 to 399.44 | 399.546 |
| B2_N1 | 35 cm boulder, s 400 | 4.17 m/s | 399.64 to 399.69 | 399.60 to 399.88 | 399.546 |

The moving boulder's 0.1 to 0.15 m is issue 196's lidar lag. The standing boulder by the
latest pose is short of the face by the EKF's error there (below). So the shift is not
constant, size-dependent or position-dependent: it is zero, for both sizes and both courses.

## The placement, traced

siw 6965d15, from the record to the world:
- `rocks._fixed` sets x, y = centreline[seg] + (u - seg_u[seg]) d + v n, with u the arc
  length along `section.npz`'s centreline (for c6b x = u, y = 0), not a resampled lane.
- The prototype hull is centred on its volume's centroid; its bounding-box centre is within
  1 cm of it.
- The embed and the surface move z only. A fixed rock is static, so nothing settles.
- `RockStream._load` subtracts the layer's origin and `merged` adds the hull's vertices; the
  world origin is (0, 0, 0) (R180_B1's log).

Run offline on the c6b record, all four fixed rocks lie at their stations within 1 cm (the
15 cm rock spans x 99.827 to 100.180, the boulder 399.546 to 400.474).

## The contacts, read again

- The ego's wheels are raycast (`tesla_model3.rig.yaml`, `wheel_query: raycast`): a wheel
  meets a rock only when the ray down its centre does, over the rock's top. R180_D1's roll
  swing began with the front axle at x 100.1, over the rock's centre at 100.0.
- R180_B1's first contact (t 1021.6, front axle 100.43, impulse 141 N s) is the body on the
  rock tile `/World/RoadRocks/s_6_0`, after the front wheel had passed over it: the 15 cm rock
  is taller than the ground clearance.

## What changes

- R180_B1's stop, 0.06 m short of the rock (issue 180's step B), stands; the "about 0.6 m
  short" this issue gave it is withdrawn.
- R180_B1's and R180_NH1's first detection distances to the station (8.0 m and 6.51 m)
  stand.
- Issue 180's low-rock remedy tables measured distances to a near face at 100.37; they are
  re-derived against 99.827 (issue 180).
- Step B v2's fixture_c6b_r181 boulder (`--rock-x 399.8`) and siw's `course/rock_check.py`
  were not affected.

## Found on the way

- *The live lane check pairs the same way.* `lane_height_check` keeps the latest
  kinematic_state (`on_pose`) and maps each cloud by it. It maps its points back to
  base_link by the same pose, so the cloud obstacle_stop reads is not moved; the lane mask
  and the height reference are looked up about v x 0.15 s ahead. Harmless on c6b's flat
  straight, not on a crest or a curve. Its own issue (asv).
- *The EKF along track.* Against the truth at its own stamp, the EKF (and NDT, to 0.01 m)
  stood 0.12 to 0.14 m behind at 4.17 m/s on R180_B1 and 0.39 to 0.43 m on B2_N1, 0.23 to
  0.29 m of it standing. B2_N1's initial guess (`/initialpose3d` at 1001.0) was 0.22 m back
  and 0.35 m right of the truth, while every GNSS sample from 1000.3 to 1003.0 was within
  0.045 m. Passed to 243 under issues 195 and 196.

## Evidence

NAS `home/2026-11-29 issue 207 cause (241)/` (SHA256SUMS): `placement207.out`,
`stamprock207.py` and its output, `ekflag207.py` and its outputs, `startpose207.out`.
