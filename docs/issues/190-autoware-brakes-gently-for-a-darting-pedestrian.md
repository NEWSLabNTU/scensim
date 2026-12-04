# 190: Autoware brakes only about 1 to 1.5 m/s^2 for a pedestrian darting into its lane

> The testing-framework studies named here (`scenarios/projects/k9f_zones`) are in
> [NEWSLabNTU/2026-scensim-testing-studies](https://github.com/NEWSLabNTU/2026-scensim-testing-studies)
> (private) since #134, at the same paths.

> **On GitHub:** [#44](https://github.com/NEWSLabNTU/scensim/issues/44) since the cutover (2026-12-03). This file is history (doc-190); findings go there as comments.

**Status:** open (243; numbered by 133, 2026-11-26). Steps (a) to (d) done and compared; the -2.50 m/s^2 is the MRM emergency stop, raised by the planning validator's deceleration check (stock), and the user's fix (b), a -6 m/s^2 emergency stop with the gate's limits raised to let it through, is on main (5cad4e9b, 2026-11-27). On the fix, (c) (CenterPoint, PEDESTRIAN) passes; (b) and (d) (the walker UNKNOWN) still strike, at about 2.3 m/s. An upstream report is drafted, not posted.
**Severity:** to be judged. With room to stop, the Autoware ego kept a gentle deceleration
until it struck the pedestrian (issue 189's contact).
**Found:** 2026-11-26, scensim 243, 092 K9f-a's exit run 2 (k9f_zones, Isaac Sim 6.2).

## What happens

K9f-a's exit run 2, the asphalt case (`2026-11-26T05-50-10_goal_stop_goal_surface-asphalt_r0`,
`/var/tmp/aeon/k9fa-logs/k9f_zones/runs/`; the ego at `max_velocity` 11.11, scensim 72a629ea's
build): the ego peaks near 8.4 m/s about x 140 and brakes at about 1 to 1.5 m/s^2 from there on.
The pedestrian, triggered when the ego reached x 132, walks from y -126.5 into the lane at
x 112. At frame 492 it is at the lane's edge (y -128.3) and the ego is at x 121.7, 9.7 m away,
at 5.8 m/s: a stop at 4 m/s^2 needs about 4.2 m. The ego keeps braking at about 1 to 1.5 m/s^2
and meets the pedestrian at x 116.1 at about 3.5 m/s (frame 516, issue 189's contact). The ice
case (`2026-11-26T05-52-05_goal_stop_goal_surface-ice_r0`) is the same, meeting it at about
4.3 m/s.

Planning or perception, not the surface: on asphalt mu 1.12, and the braking asked never came
near either surface's limit.

## What to look at (not done yet)

When the pedestrian entered Autoware's objects (`/perception/object_recognition/objects`) and the
planner's stop reason in the run's record; whether the ego's brake request reached the vehicle
(aib's command against the truth's `command`); the scensim profile's deceleration limits.

## Amendment, 2026-11-26 (243): what run 2's records show, offline

Read from the two runs' gap traces alone (the truth carries Autoware's command per frame:
`entities.ego.command.acceleration` and `.velocity`). The runs recorded no bag and the planner
containers logged no stop reasons, so what perception saw is not in the record.

**Two corrections to "What happens" above.**

1. The gentle braking is the goal approach, not a reaction to the pedestrian. The route's goal is
   x 104, 8 m past the pedestrian's path (x 112). The command turns negative at frame 432 (x 143.6,
   8.5 m/s) and settles at -1.0 to -1.08 m/s^2 by frame 452. That is before the pedestrian moves:
   it first leaves y -126.50 at frame 460. Autoware's normal deceleration bound is
   `min_acc: -1.0` (`autoware_launch` 1.5.0, `planning/scenario_planning/common/common.param.yaml`),
   and a stop from 8.5 m/s over the 39 m to the goal needs 0.93 m/s^2.
2. Autoware did react, harder than 1.5 m/s^2, but late. In the asphalt case the commanded
   velocity breaks from the goal profile at frame 496 (6.02 to 5.22 m/s between frames 492 and
   496). The commanded acceleration reaches -2.08 at frame 500 and -3.08 at frame 504, then holds
   at -2.5 until the stop. -2.5 is the same file's limit bound (`limit.min_acc: -2.5`). The
   vehicle followed: from frame 504 to 508 the speed fell 4.83 to 4.23 m/s, 3.0 m/s^2 against
   3.08 asked. Actuation is not the problem. The ice case is the same shape 32 frames earlier:
   it breaks from the profile at frame 464 and holds at -2.5 from frame 472.

**The geometry, measured from the bumper.** The figure "9.7 m away" above is base_link to the
pedestrian's centre; it has issue 189's error. The Model 3's box runs 1.416 + 2.396 = 3.812 m
ahead of base_link, and the pedestrian is a 0.6 m box. At frame 492 the bumper is at x 117.84 and
the pedestrian's near face at x 112.30: a gap of 5.54 m at 5.84 m/s. Stopping in it would need
3.1 m/s^2 with no delay at all, which the -2.5 bound forbids (6.82 m). So once Autoware reacted
where it did, contact followed.

**When it reacted.** The ego's left side is at y -128.29 (centre -129.37, half width 1.08). The
pedestrian's near face reaches that line at about frame 488 (centre y -127.99). The command
changes between frames 492 and 496, 0.2 to 0.4 s later. Nothing in the command answers the
pedestrian before its body enters the ego's swept band, though it had been walking towards the
lane for 1.4 s (frame 460 onward). At frame 460 the bumper was 16.2 m from it at 7.49 m/s; a stop
at -2.5 then needs 11.2 m, leaving about 0.65 s for perception and planning.

**So the question 190 asks becomes:** why does the Autoware stack react only to an object inside
the ego's path, and not to a pedestrian whose predicted path crosses it? `motion_velocity_planner`'s
`run_out` module exists for exactly this and is launched by default (`tier4_planning_launch`
`motion_planning.launch.xml`, `launch_run_out_module` default true). Whether it ran in this stack,
and why it did not act, is open.

## Plan, 2026-11-26 (243): not started; each step needs 133's go

Offline first, no simulator:

1. Read the profile's planning launch and parameters (`autoware_sim_profile`), and record whether
   `run_out`, `obstacle_stop` and `dynamic_obstacle_stop` are launched and with what parameters
   (`run_out`'s object classes, its detection method, its deceleration limits). Read the live set
   from run 2's ego `play_launch.log` and its `load_node` list as well, since the record shows
   `motion_velocity_planner` loaded, but not its plugin list.
2. Read `map_based_prediction`'s pedestrian handling for a pedestrian away from a crosswalk (the
   pedestrian walks across at x 112, which is not on a crosswalk in Town01's lanelet2 map; to be
   checked against the map). If prediction keeps it on its sidewalk lanelet, `run_out` has nothing
   to stop for.

Then one recorded run on the same testbench (asphalt only; my CARLA nowhere near; Isaac alone,
with the memory guard), recording `/perception/object_recognition/objects` (the
objects with their predicted paths), the `motion_velocity_planner` debug
topics (its planning factors and `run_out` debug markers) and `/planning/scenario_planning/trajectory`.
Predictions, written now:

- P1: the pedestrian is in the objects within 0.5 s of first moving (by frame 470).
- P2: its predicted path crosses the ego's lane before frame 488.
- P3: if P1 and P2 hold, `run_out` either did not run or did not act; the planning factors say
  which. If P2 fails, the cause is prediction and `run_out` never had a crossing to answer.

What follows depends on which holds; any change to the profile is a separate roadmap step with
its own exit, not part of this issue.

## Plan step (a), 2026-11-26 (243): what the stack launches, read offline

Read from the installed Autoware 1.5.0 (`/opt/autoware/1.5.0/share/autoware_launch`, below
`AL`) and from `autoware_sim_profile` at the pin run 2 built (below `PROF`). No simulator ran.
Paths under `AL/config/planning/scenario_planning/` are shortened to `.../`.

**The detector.** Run 2's pilot is `{kind: autoware, args: {max_velocity: 11.11}}`
(`scenarios/projects/k9f_zones/testbench.yaml:29-30`), so it names no detector. The profile's
default is `lidar_detection_model` `clustering` (`PROF/launch/autoware.launch.xml:128`).
Euclidean clustering with shape estimation labels what it finds UNKNOWN, unless the tracker
gives it a class. The pedestrian here is a 0.6 x 0.6 x 1.8 m box (`isaac:box` in the gap trace's
entity record), not a person mesh. Whether it was labelled UNKNOWN or PEDESTRIAN is not in run 2's
record.

**Which modules run.** `PROF/launch/autoware.launch.xml:279` includes the profile's
`sim_preset.yaml` before autoware_launch includes its `default_preset.yaml`. A preset's
`arg` keeps the value set first, so the profile's choices win where both name an argument (the
profile's own comment, `PROF/launch/autoware.launch.xml:275-278`).
- `run_out`: on. The profile sets `launch_run_out_module` true (`PROF/config/planning/preset/sim_preset.yaml:76`,
  listed there among the behaviour velocity modules, where `run_out` lived before 1.5). Autoware's
  preset agrees (`AL/config/planning/preset/default_preset.yaml:124`). In 1.5.0 it is a
  `motion_velocity_planner` module.
- `dynamic_obstacle_stop`: on (`sim_preset.yaml:96`; `default_preset.yaml:115`).
- `obstacle_stop`: on (`default_preset.yaml:106`); the profile does not name it.
- `road_user_stop`: on (`default_preset.yaml:130`); the profile does not name it.
- `crosswalk` and `walkway`: the profile sets both (`sim_preset.yaml:43,46`); the pedestrian
  crosses at x 112, away from any crosswalk in this scenario.

**What each does with this pedestrian.**
- `run_out` stops for predicted collisions, but only with objects labelled PEDESTRIAN, BICYCLE or
  MOTORCYCLE (`target_labels`, `.../lane_driving/motion_planning/motion_velocity_planner/run_out.param.yaml:42`).
  It ignores an object already on the ego's trajectory footprint (`:48`; obstacle_stop's job) and a
  pedestrian on a crosswalk or walkway lanelet (`:73`). Its stop may brake up to 5 m/s^2 before it
  is reported as an error (`:31`). An UNKNOWN object is not a target at all.
- `road_user_stop` takes pedestrians (`road_user_stop.param.yaml:35`) but not UNKNOWN (`:38`).
- `obstacle_stop` ignores crossing obstacles (`obstacle_stop.param.yaml:5`,
  `ignore_crossing_obstacle: true`). For UNKNOWN objects it checks only those inside the ego's
  footprint (`check_outside`, `unknown: false`, `:58-60`), widened by a 0.3 m lateral margin (`:72`).
  It names a deceleration limit of -1.2 for UNKNOWN (`:37-38`).
- `dynamic_obstacle_stop` names no label filter in its parameters; it takes objects moving above 0.5 m/s (`dynamic_obstacle_stop.param.yaml:5`),
  but only beyond 1.0 m of the ego's footprint (`:11`), only after 0.5 s of continuous detection
  (`:9`), and ignores collisions it judges unavoidable by stopping (`:12`).
- `map_based_prediction` predicts pedestrians and UNKNOWN objects 10 s ahead
  (`AL/config/perception/object_recognition/prediction/map_based_prediction.param.yaml:5-6`); its
  crosswalk logic applies to pedestrians near a crosswalk (`:10-12`), which this one is not.

**What this suggests, a hypothesis for (b), not a finding.** If the box was labelled UNKNOWN,
then `run_out` and `road_user_stop` could not see it. `obstacle_stop` sees it only once its body
is within 0.3 m of the ego's swept band. That happens at about frame 484 (centre y -127.69); the
command changed between frames 492 and 496. That fits the record: no answer during its walk,
then a stop once it was in the path. `dynamic_obstacle_stop` may have seen it during the walk and
then dropped it. With a stop limit of 2.5 m/s^2 the collision was unavoidable from frame 492,
and `:12` tells it to ignore such collisions.

One thing does not fit: the command reached -3.08 and held -2.5, beyond the -1.2 that
`obstacle_stop` names for UNKNOWN (`:38`). Either that limit does not bind with
`suppress_sudden_stop: false` (`:6`), or another module made the stop. The planning factors in
(b) say which.

**Predictions for (b), amended 2026-11-26 (243) before any run.** P1 to P3 above stand. Added:
- P4: the pedestrian box is labelled UNKNOWN in `/perception/object_recognition/objects` for
  most of its walk.
- P5: if P4 holds, the stop comes from `obstacle_stop` (its planning factor), and `run_out` shows
  no decision for the object.
- P6: if P4 fails (labelled PEDESTRIAN), `run_out` shows a collision for it before frame 488,
  and the question becomes why it did not stop. Its ignore rules (`:48`, `:73`) come first.

A natural check of the label's effect is the same run with a person-shaped pedestrian or with
`lidar_detection_model:=centerpoint`. That is a separate run for 133 to decide, after (b).

## Plan step (b), 2026-11-26 (243): the recorded run, and what it shows

**The run.** `2026-11-26T13-20-19_goal_stop_goal_surface-asphalt_r0`, 13:20 to 13:21 on
newslab-server243, Isaac Sim 6.2. It used the K9f-a gate's install (scensim 91d3e9ab;
91d3e9ab..f95ead0f is docs only), on a copy of k9f_zones with `logging.capture: full` and a
`logging.topics` list, asphalt case only. The run directory, its bag, the decoder and its output
are on the NAS, `home/2026-11-26 190 b run (243)/` (with SHA256SUMS). The decoder is `bag190.py`,
run with Autoware 1.5.0 sourced.

The verdict is failed: `SimulationFailure: ... "ego_hits_ped"`. This time SSv2's own collision
condition fired, unlike run 2 (issue 189). The contact report holds one contact, `ped`
(pedestrian), first at SSv2 frame 538, max impulse 6189.7 N*s. Under the contact judge on main
since 4dacfd6f, an undeclared actor contact at any impulse, this run fails the same way. That is
not a new failure.

**Recorded and not.** The bag holds the objects (`/perception/object_recognition/objects`, 253
messages), the tracked objects (253), and the planning factors of seven of the nine modules
named (219 each). `obstacle_velocity_limiter` and `boundary_departure_prevention` published none.
It also holds both trajectories, both control commands, the kinematic state and the vehicle
status. Three things were not recorded:
- `/perception/object_recognition/detection/objects`;
- the motion_velocity_planner's `debug/markers` (0 messages);
- the per-module `debug/<module>/debug_markers`.
Those names were read from the libraries' strings and do not match the live ones. Nothing below
depends on them.

**Times.** Sim seconds from the episode's start; the bag's stamps minus the 1000 s base. The
pedestrian appears at the trigger and is in the objects by 24.25 s. It first moves at frame 486
(24.25 s) and walks from y -126.5 towards the lane at about 1.5 m/s. The ego's left side is at
y -128.3.

**The objects: P1 and P4 hold, P2 fails.** At every message from 24.25 s to the contact, the
pedestrian box is one object labelled `UNKNOWN` with probability 1.00, its position tracking the
truth (y -126.55 at 24.25 s, -127.89 at 25.65 s, -129.09 at 26.50 s). Its velocity is
**(0.00, 0.00)** in both the tracked and the predicted objects throughout. So its one predicted
path (confidence 1.00) stays where the object is: at 25.65 s it starts and ends at
(112.0, -127.9). The predicted path never crosses the lane while the object is still outside it.

The reason is in Autoware 1.5.0's tracker parameters
(`AL/config/perception/object_recognition/tracking/multi_object_tracker/multi_object_tracker_node.param.yaml:18-19`):
`enable_unknown_object_velocity_estimation: true` and `enable_unknown_object_motion_output: false`.
The tracker estimates an UNKNOWN object's velocity but publishes it as zero. The profile's
generated copy carries the same values
(`PROF/config/perception/object_recognition/tracking/multi_object_tracker/multi_object_tracker_node.param.yaml:21-22`).

**The planner: P3's second branch, and P5.** P2 failed, so the cause is perception: no module had a
crossing to answer. Every module that names a stop condition sees a still object off the path:
- `run_out` excludes UNKNOWN by label (`run_out.param.yaml:42`);
- `dynamic_obstacle_stop` ignores objects slower than 0.5 m/s (`dynamic_obstacle_stop.param.yaml:5`),
  and this one reads 0;
- `obstacle_stop` checks UNKNOWN only inside the footprint (`obstacle_stop.param.yaml:58-60`).

In the window from 23.0 s to 27.2 s, only `obstacle_stop` published a planning factor; the six
others published empty factor lists. Its first factor is at 25.70 s (behaviour 3, a stop), with
the stop point 0.9 m ahead of the ego. The object's centre is at y -127.89 to -128.08 then: its
near face is inside the ego's left side plus the 0.3 m lateral margin (`:72`). From 25.80 s the
stop point lies behind the ego (distance -0.0, then -0.7 to -4.9 m). The stop came from
`obstacle_stop`, and `run_out` showed no decision, as P5 predicted.

**The -3.08 misfit, resolved in part.** As in run 2, the command goes past `obstacle_stop`'s
-1.2 limit for UNKNOWN: -1.23 at 25.75 s, -2.00 at 26.05 s, -3.00 at 26.25 to 26.30 s, then -2.50
until the stop. Only `obstacle_stop` asked for a stop, so no other module explains it. The stop
point it planned was already at or behind the ego from 25.80 s. A stop the -1.2 limit cannot
reach in time is still planned (`abandon_to_stop: false`, `:41`), and the deceleration beyond
-1.2 comes from downstream of the planner. Which stage sets -3.00 and then -2.50 (the velocity
smoother's `limit.min_acc` -2.5, or the controller) is not in these topics.

**Times against run 2.** The ego reached the trigger at 7.6 m/s and passed x 121 at 5.8 m/s,
as in run 2. The first `obstacle_stop` factor (25.70 s) came 1.45 s after the pedestrian started
walking (24.25 s); in run 2 the command changed 1.6 to 1.8 s after. Contact came at 26.9 s
(frame 538).

**What follows, for 133.** The pedestrian box is UNKNOWN, and UNKNOWN motion is not published,
so no module can see the crossing coming. These would change that:
- `enable_unknown_object_motion_output: true` in the profile. `dynamic_obstacle_stop` could then
  see a 1.5 m/s object; `run_out` still could not, by label.
- A pedestrian that perception labels PEDESTRIAN: a person-shaped asset, or
  `lidar_detection_model:=centerpoint`. `run_out` and `map_based_prediction`'s pedestrian paths
  then apply.

Each would be its own step with its own predictions, not part of this issue. The first changes
Autoware's behaviour for every UNKNOWN object in every scensim run, so it needs a decision on the
profile, not only on this scenario.

## Correction, 2026-11-26 (243): the pedestrian wears a walker

Step (a) above says the pedestrian is "a 0.6 x 0.6 x 1.8 m box ... not a person mesh". That is
wrong for what the lidar sees. The gap trace's `asset: isaac:box` names the collider. The Isaac
world server dresses every pedestrian in a CARLA walker (roadmap 044 C,
`scensim_isaac_world/world.py`, `walker_gait.pick`; `vehicle_assets.add_walker_body`) and makes
the box invisible. Run (b)'s world server log says so: `first bp_walker_male_eurow_owv_v2 in this
world server: rendered in 3.7 s`. So the lidar saw a person-shaped, animated mesh, and
`clustering` still labelled it UNKNOWN. Euclidean clustering with shape estimation gives no class
from shape. Step (b)'s conclusions stand, since they rest on the label and on the zero velocity,
not on the shape.

## Plan, steps (c) and (d), 2026-11-26 (243): before any run

The user's choice, through 133: measure both changes separately on the same case (goal_stop,
asphalt), with run (b) `2026-11-26T13-20-19_goal_stop_goal_surface-asphalt_r0` as the baseline,
then decide.

**What is recorded.** The same topics as (b), with the three empty ones replaced:
- the motion_velocity_planner's debug markers recorded under both patterns its libraries' strings
  allow (`<node>/debug/<module>/debug_markers` and `<node>/<module>/debug_markers`);
- `/perception/object_recognition/detection/objects`, kept;
- `/perception/object_recognition/detection/centerpoint/objects` for (c).
A `ros2 topic list` of the ego's domain is taken once the pilot is ready, so the right names are on
record for the next run.

**Step (c): stock Autoware, a pedestrian perception labels PEDESTRIAN.** The cheaper route, a
person-shaped asset, is already in place (the correction above) and does not change the label. So
(c) is `lidar_detection_model:=centerpoint` (full CenterPoint, the profile's choice for it) on the
same walker. It is set as the pilot's argument in a copy of the testbench, beside
`max_velocity: 11.11`. TensorRT 10.8.0 is at `/var/tmp/aeon/tensorrt-10.8.0/lib`, set as
`autoware.tensorrt_lib` in that copy's host settings; its two engines are on the host
(`~/autoware_data/lidar_centerpoint/`). The card floor and the guard are as in (b);
CenterPoint adds about 600 MiB at peak.

Predictions for (c):
- C1: CenterPoint labels the walker PEDESTRIAN (highest probability) for most of its walk, from
  within 0.5 s of its first movement. This is the least certain of the four: CenterPoint was not
  trained on Isaac's RTX lidar returns from a CARLA walker.
- C2: its tracked velocity is non-zero and within 0.5 m/s of its 1.5 m/s walk while it walks, and
  its predicted path crosses the ego's lane.
- C3: `run_out` publishes a stop or slowdown factor for it before it reaches the ego's side line
  (in (b), at about 25.65 s, 1.4 s after it starts walking).
- C4: the ego stops without contact. This is less sure than C3. At the walk's start the bumper is
  about 16 m away at 7.4 m/s. A stop at -2.5 needs 10.9 m, plus `run_out`'s 2.5 m distance buffer
  and about 0.6 s of on-time buffer and tracking, about 17.8 m in all. So a contact at low speed
  (under 2 m/s) is about as likely as none.

**Step (d): the tracker publishes an UNKNOWN object's motion.** `enable_unknown_object_motion_output:
true`, with clustering kept, for this testbench only and not as the profile's default. On Autoware
1.5.0 the profile passes the tracker its parameter file as a fixed value
(`PROF/launch/components/tier4_perception_component.launch.xml:230-231`), so no run-time argument
reaches it today. The narrow route is a profile launch argument for that file, its default
unchanged, which the testbench sets to a copy with the one value changed. That is a change to
`autoware_sim_vehicle` (its own commit, pins, `just gate`), so it waits for 133's go.

Predictions for (d):
- D1: the walker stays UNKNOWN, and its tracked velocity is non-zero (about 1.5 m/s across the
  lane) from within 1 s of its first movement.
- D2: `dynamic_obstacle_stop` publishes a stop factor for it before `obstacle_stop`'s first one,
  and before it reaches the ego's side line.
- D3: `run_out` publishes no factor for it (UNKNOWN is not in its `target_labels`).
- D4: contact is no less likely than in (c). `dynamic_obstacle_stop` needs 0.5 s of continuous
  detection and drops collisions it judges unavoidable (`dynamic_obstacle_stop.param.yaml:9,12`),
  so it may act and then let go.

**The comparison** for the user, after both: per run, the label, the velocity, which module
stopped and when (relative to the walk's start), the peak commanded deceleration, the speed at
contact or the stop distance, and the verdict, against (b).

**Amendment to (c)'s predictions, 2026-11-26 14:08 (243), before the run.** The profile's
`use_multi_channel_tracker_merger` defaults to true (`PROF/launch/autoware.launch.xml`, issue
028). With centerpoint, the tracker then takes only CenterPoint's objects and
detection_by_tracker's, so an object CenterPoint does not detect never reaches planning:
clustering's UNKNOWN is not a fallback. Hence:
- C0: if C1 fails because CenterPoint does not detect the walker at all, the objects hold
  nothing for it and no module stops for it, not even `obstacle_stop` (b's late stop). The ego
  then meets it at near goal-approach speed (about 6 m/s rather than b's 3.5).
- C1, stated more fully: the walker is in the objects, labelled PEDESTRIAN, for most of its walk.
Full CenterPoint needs about 2.05 GB of VRAM at peak against tiny's 1.46 (CLAUDE.md), so (c)'s
card floor is 14336 MiB, 2048 above (b)'s 12288.

## Plan step (c), 2026-11-26 (243): full CenterPoint, the recorded run

**The run.** `2026-11-26T23-31-45_goal_stop_goal_surface-asphalt_r0`, 23:31 to 23:33 on
newslab-server243, Isaac Sim 6.2, asphalt case only. It ran from a clean install of main
9ed62536 (`wt-190d`, the acb workspace then scensim, built 16:35 to 16:55), on a copy of
k9f_zones with `lidar_detection_model: centerpoint` beside `max_velocity: 11.11`, TensorRT 10.8.0
from the host settings, and the same recording as (b) plus the CenterPoint detections and the
debug markers. The waiter held from 14:06 until the card had 14336 MiB free for 2 minutes; the
card peaked at 25440 MiB used during the run. The run directory, its bag, the decoder
(`bag190c.py`, (b)'s with the CenterPoint topic added) and its output, the runner and the live
topic list are on the NAS, `home/2026-11-26 190 c run (243)/` (with SHA256SUMS).

The verdict is failed: `UndeclaredContact: 'ped' (pedestrian) 2215.9 N*s`, first at SSv2 frame
543 (27.15 s), 125 contact frames.

**The live topic names.** The per-module debug markers are
`<motion_velocity_planner>/<module>/debug_markers` (recorded: 369 messages each);
`<motion_velocity_planner>/debug/markers` exists and published nothing. CenterPoint publishes
`/perception/object_recognition/detection/centerpoint/objects` (757 messages) in the sensor
frame, which the decoder's map-frame filter does not select; the labels below are the tracked
and predicted objects'.

**Times.** Sim seconds from the episode's start. The pedestrian first moves at frame 477
(23.80 s; (b): 24.25 s), from y -126.5. The ego is then at x 133.2 and 7.7 m/s.

**C0 does not arise; C1 holds in its label and fails in its timing.** The pedestrian is in the
tracked and predicted objects at every message from 24.85 s to the end of the run, as one object
labelled `PEDESTRIAN` with probability 1.00. It was not in them while it stood (6.45 s to
23.80 s) nor for its first 1.05 s of walking: C1's "from within 0.5 s of its first movement"
fails. It was labelled for 2.3 s of the 3.35 s from its first movement to the contact (69 %),
so "for most of its walk" holds.

**C2 holds after a 0.3 s ramp.** Its tracked velocity is 0.13 m/s at 24.85 s, 0.90 at 25.15 s,
1.14 to 1.47 m/s from 25.25 s to 26.25 s, then falls as it is stopped by the car (0.70 at
27.15 s). From 25.15 s its best predicted path (confidence 1.00) crosses the lane: its point at
index 10 lies at y -132 to -136, past the ego's line (y -129.4).

**C3 holds, at the margin; and `run_out` is not first.** The factors, by first appearance:

| time | module | factor |
|---|---|---|
| 25.00 s | `road_user_stop` | stop, 8.2 m ahead |
| 25.20 s | `obstacle_stop` | stop, 2.4 m ahead |
| 25.30 s | `obstacle_slow_down` | slow to 5.3 m/s in 3.9 m, stop in 7.7 m |
| 25.40 s | `run_out` | slow down to 4.47 m/s in 4.6 m |
| 25.60 s | `run_out` | stop, 3.4 m ahead |

The pedestrian's centre crosses the ego's left side line (y -128.3) at about 25.6 s, so
`run_out`'s slowdown comes before it and its stop at it. `road_user_stop` (Autoware 1.5.0's stop
for road users such as pedestrians) was first, 1.20 s after the walk began; in (b) the first
factor (`obstacle_stop`) came 1.45 s after. `dynamic_obstacle_stop` and `out_of_lane` published
none in that window. `obstacle_stop`'s stop point was behind the ego from 25.60 s, as in (b).

**C4 fails: a low-speed contact.** The command went to -1.82 m/s^2 at 25.20 s, peaked at -2.82
at 25.40 s, and held -2.50 from 25.60 s until the stop. The ego was at 7.19 m/s at 24.25 s,
6.39 at 25.00 s, 4.35 at 26.00 s, 1.91 at 27.00 s and 1.58 m/s at 27.15 s, when the contact
began; it was stopped at 27.25 s (x 116.12, its base_link). C4 had put a contact under 2 m/s
about as likely as none; this is that branch.

**(b) and (c) side by side.**

| | (b) clustering | (c) full CenterPoint |
|---|---|---|
| walk starts | 24.25 s | 23.80 s |
| label | UNKNOWN 1.00 | PEDESTRIAN 1.00, from 1.05 s after the walk began |
| tracked velocity | 0.00 throughout | up to 1.47 m/s, about 1.4 m/s across the lane |
| predicted path | static | crosses the lane |
| first module, and when after the walk began | `obstacle_stop`, 1.45 s | `road_user_stop`, 1.20 s; then `obstacle_stop`, `obstacle_slow_down`, `run_out` |
| peak commanded deceleration | -3.00 | -2.82, then -2.50 |
| ego speed at contact | about 3.5 m/s (26.9 s) | 1.58 m/s (27.15 s) |
| contact, max impulse | 6189.7 N*s | 2215.9 N*s |
| verdict | failed | failed |

So a pedestrian labelled PEDESTRIAN with its motion brings four modules to it, and the contact
speed falls by more than half, but the ego still does not stop in time. Two things cost the
time. CenterPoint did not hold the walker until 1.05 s after it moved, where clustering held it
before it moved. And the deceleration stays at -2.50 (as in (b), set downstream of the planner)
once the stop is planned. (d), the tracker's UNKNOWN motion with clustering, runs next on the
same install.

## Plan step (d), 2026-11-26 (243): the tracker's UNKNOWN motion, the recorded run

**The run.** `2026-11-26T23-38-53_goal_stop_goal_surface-asphalt_r0`, 23:38 to 23:40 on
newslab-server243, the same install as (c) (main 9ed62536), with clustering and the pilot
argument `multi_object_tracker_node_param_path` set to a copy of the profile's tracker file that
differs in one line, `enable_unknown_object_motion_output: true`. The tracker loaded it: its
parameter file in the stack's node log holds `enable_unknown_object_motion_output: true`. The
run directory, the bag, the decoder's output, the tracker's command line and parameter files,
and the runner are on the NAS, `home/2026-11-26 190 d run (243)/` (with SHA256SUMS).

The verdict is failed: `SimulationFailure: ... "ego_hits_ped"` (SSv2's own collision
condition, as in (b)). The contact report: `ped`, first at SSv2 frame 516 (25.80 s), max impulse
5855.5 N*s.

**Times.** The pedestrian first moves at frame 459 (22.90 s), with the ego at 7.66 m/s. It is in
the objects from 23.20 s.

**D1 holds in part.** The walker is `UNKNOWN` (1.00) throughout, and its motion is now
published: 0.35 m/s at 23.80 s (0.9 s after the walk began), 1.0 m/s at 24.50 s, 1.33 to
1.38 m/s from 25.00 s. "About 1.5 m/s from within 1 s" does not hold: it is non-zero within 1 s
but reaches 1.0 m/s only after 1.6 s, and peaks at 1.38. The velocity lies along the object's
own y axis (x about 0, y up to 1.38), since an UNKNOWN object's heading is not its direction of
motion. Its predicted path (confidence 1.00) crosses the lane from about 23.9 s.

**D2 fails, and could not have held.** `dynamic_obstacle_stop` published no factor and drew no
debug marker in the window. Its object filter (autoware_universe 0.48.0, the version Autoware
1.5.0 pins: `autoware_motion_velocity_dynamic_obstacle_stop_module/src/object_filtering.cpp`,
`filter_predicted_objects` and `is_vehicle`) keeps only objects with a vehicle label (CAR, BUS,
TRUCK, TRAILER, MOTORCYCLE, BICYCLE) and a longitudinal speed `twist.linear.x` of at least
0.5 m/s. An UNKNOWN object is excluded by its label, and this one also by its speed's direction.
A PEDESTRIAN would be excluded too.

**Correction to step (b)'s "What follows".** It said that with the motion output on
"`dynamic_obstacle_stop` could then see a 1.5 m/s object". That is wrong: the module never
considers a pedestrian or an UNKNOWN object, whatever its motion. D2's premise was the same
error.

**D3 holds.** `run_out` published nothing (UNKNOWN is not in its target labels).

**D4 holds.** Only `obstacle_stop` acted, as in (b): its first stop factor at 24.60 s (1.70 s
after the walk began; the walker's centre at y -127.93), the stop point behind the ego from
24.80 s. The command went to -1.49 at 24.70 s, -2.34 at 25.00 s, peaked at -3.34 at 25.20 s,
then held -2.50. The ego was at 5.83 m/s at 24.60 s and 3.34 m/s at the contact.

## The comparison (b), (c), (d), 2026-11-26 (243)

| | (b) clustering, stock | (c) full CenterPoint | (d) clustering, UNKNOWN motion on |
|---|---|---|---|
| walk starts | 24.25 s | 23.80 s | 22.90 s |
| in the objects, after the walk began | at once | 1.05 s | 0.30 s |
| label | UNKNOWN | PEDESTRIAN | UNKNOWN |
| tracked speed | 0 | up to 1.47 m/s | up to 1.38 m/s |
| predicted path crosses the lane | no | yes | yes |
| modules that stop for it | `obstacle_stop` | `road_user_stop`, `obstacle_stop`, `obstacle_slow_down`, `run_out` | `obstacle_stop` |
| first stop factor, after the walk began | 1.45 s | 1.20 s | 1.70 s |
| peak commanded deceleration, then | -3.00, then -2.50 | -2.82, then -2.50 | -3.34, then -2.50 |
| ego speed at contact | about 3.5 m/s | 1.58 m/s | 3.34 m/s |
| max impulse | 6189.7 N*s | 2215.9 N*s | 5855.5 N*s |
| verdict | failed | failed | failed |

**What each option changes.** Only a PEDESTRIAN label brings Autoware's pedestrian modules to the
walker (`road_user_stop` first, then `run_out`), and only (c) cut the contact speed (by more than
half). The tracker parameter alone, (d), publishes the motion but no module that would act on
an UNKNOWN object's motion uses it: the result is (b)'s, one module and a contact at the same
speed.

**Where the time goes, separately.**
- *The pickup.* CenterPoint held the walker only 1.05 s after it began to walk; clustering held
  it at once in (b) and after 0.30 s in (d). The tracker parameter does not touch detection, so
  it cannot change this; in (c) it is CenterPoint's own delay.
- *The deceleration floor.* In all three runs the command holds -2.50 m/s^2 once the stop is
  planned (after a brief peak of -2.8 to -3.3). That is the MRM emergency stop taking the
  command over (the next section), downstream of the planner, so neither the detector nor the
  tracker parameter can change it.

Whether this scenario can be passed at all needs that floor read: at -2.50 m/s^2 from 7 m/s the
ego needs 9.8 m, and in (c) the first stop came with the walker 1.20 s into its walk.

## Where the -2.50 m/s^2 comes from (243, 2026-11-26; read only)

**Prediction, before reading any file or topic for it.** The floor is the planning stack's
`limit.min_acc: -2.5` (Autoware's planning `common.param.yaml`), the velocity smoother's hard
deceleration limit: the smoothed trajectory's acceleration is clipped there, and the
controller's command follows it. If so, the trajectory's acceleration ahead of the ego holds
-2.50 while the command does; stock Autoware, not ours. The other candidates
(`vehicle_cmd_gate`'s `lon_acc_lim`, the longitudinal controller's limits, obstacle_stop's
`limit.min_acc`, the profile's or acb's overrides) are read too, and the stage is named from
the recorded topics: the trajectory, the trajectory follower's command and the gate's.

**Result: the prediction fails. The -2.50 is the MRM emergency stop's target, which took the
command over from the controller.** Read from (c)'s bag, then confirmed in (b)'s and (d)'s:
- The smoothed trajectory did not stop at -2.5. Its acceleration at the ego's point was -1.79 at
  25.20 s and -9.45 at 25.40 s, with -6.6 to -13.3 m/s^2 just ahead, and from 25.60 s it
  asked for a stop where the ego stood.
- The controller (`/control/trajectory_follower/control_cmd`) followed it down to -3.47, then
  held -3.40, its stop-state acceleration (`stopped_acc` and `smooth_stop_strong_stop_acc`,
  -3.4 in the longitudinal controller's `pid.param.yaml`).
- The gate's output (`/control/command/control_cmd`) left the controller's at 25.45 s. From
  then on it carries jerk -1.5 at the switch, then a flat -2.50, a velocity that falls by
  exactly 0.125 m/s per 0.05 s step (2.5 m/s^2, open loop: 5.523, 5.398, 5.273 ...), and the
  steering frozen at 0.007 rad, while the controller asks for -3.40 and velocity 0. That is the
  MRM emergency stop operator's command, which the gate selects in an emergency.
- Its parameters: `target_acceleration: -2.5`, `target_jerk: -1.5`
  (`autoware_launch/config/system/mrm_emergency_stop_operator/mrm_emergency_stop_operator.param.yaml`,
  Autoware 1.5.0's, which the profile passes unchanged, `PROF/launch/autoware.launch.xml:515`).
- The same takeover, jerk -1.5 then -2.50, is in (b) from 26.35 s and in (d) from 25.25 s.

**Stock or ours.** The value is stock Autoware. Ours, read alongside it:
- the profile's `mrm_handler.param.yaml` differs from stock: `use_comfortable_stop: false`
  (stock true) and longer timeouts (`timeout_operation_mode_availability` 30.0 against 0.5,
  `timeout_call_mrm_behavior` and `timeout_cancel_mrm_behavior` 5.0 against 0.01). With the
  comfortable stop off, any MRM here is the emergency stop; with it on, it could have been a
  softer one, not a harder one;
- the profile's `pid.param.yaml` differs from stock only in `max_pitch_rad`/`min_pitch_rad`;
- the gate's parameters are stock (`lon_acc_lim_for_lon_vel` 5.0; `emergency_acceleration`
  -2.4, which is not the -2.50 seen).

**What raised the MRM is not recorded.** The bag holds no `/system` topic, and no node logged
it. *Hypothesis, untested:* Autoware's autonomous emergency braking (pointcloud based, enabled,
`a_ego_min: -3.0`) saw the walker and raised the emergency. A rerun recording
`/system/fail_safe/mrm_state`, `/diagnostics` and the AEB's debug output would show it.

**The effect.** The emergency stop made the braking weaker, not stronger: the controller was
asking for -3.40 and the trajectory for far more when the MRM capped the command at -2.50. From
(c)'s 5.5 m/s at the takeover, -2.50 needs 6.1 m to stop, -3.40 needs 4.5 m, and -8 needs
1.9 m (estimates without jerk or actuator delay). A production car's AEB brakes at about -6 to
-10 m/s^2 in full braking on dry asphalt (Euro NCAP's AEB tests run cars to full braking; a
Model 3's limit is about -9 to -10). So against an AEB-level stop the -2.50 is a quarter to
two fifths of it. Nothing is changed here; whether the MRM's target or the AEB's role should
change is the user's call through 133.

## What raises the MRM: (c) again, recording the system side (243, 2026-11-26)

**The run, planned.** Step (c) again, with the same install (main 9ed62536), testbench and
CenterPoint, recording in addition (names from (c)'s live topic list):
`/system/fail_safe/mrm_state`, `/system/emergency/*` (control_cmd, hazard_status and the rest),
`/system/mrm/emergency_stop/status` and the comfortable stop's and pull over's,
`/system/operation_mode/state` and `availability`, `/system/emergency_holding`,
`/diagnostics`, `/diagnostics_agg`, `/diagnostics_graph/status` and `struct`, and
`/control/autonomous_emergency_braking/` `metrics`, `debug/rss_distance`, `debug/markers` and
`virtual_wall`. Nothing in the profile changes.

**Predictions, before the run.**
- E1 (the named one): the MRM is raised by Autoware's autonomous emergency braking. A
  `/diagnostics` status from `autonomous_emergency_braking` goes to ERROR (its emergency stop),
  the diagnostics graph marks the operation unavailable, and `mrm_state` goes to
  MRM_OPERATING with behaviour EMERGENCY_STOP, before the gate's command takes the
  emergency stop's shape (jerk -1.5, then -2.50).
- E2: from AEB's first ERROR to the first emergency command at the gate is at most 0.2 s (AEB
  at 10 Hz, the MRM handler, the operator at 30 Hz, the gate at 10 Hz).
- E3: AEB's decision is its RSS check: at its first ERROR, its RSS distance exceeds the
  distance to the nearest obstacle point on its path, and that point is the walker.
- If E1 fails, the other sources read are the control validator, the operation mode's
  availability and the topic state monitors, through the same diagnostics.

**Result (the run `2026-11-27T00-01-20_goal_stop_goal_surface-asphalt_r0`, 00:01 to 00:03; on
the NAS, `home/2026-11-26 190 mrm trigger run (243)/` with SHA256SUMS, the decoder
`mrm190.py` and its output). E1 fails: the MRM is raised by the planning validator, not by
AEB.** The run failed as (c) did (an undeclared contact with `ped`, 1839.3 N*s, first at 26.6 s).
The chain, in sim seconds:

| time | what |
|---|---|
| 24.40 | the published trajectory's minimum acceleration is -3.22 m/s^2 |
| 24.50 | it is -11.18 (point 44); `/diagnostics`: `planning_validator: trajectory_validation_deceleration` goes to ERROR, "deceleration is too large" |
| 24.55 | `control_validator: control_validation_will_overrun_stop_point` goes to ERROR |
| 24.60 | the diagnostics graph: `/autoware/planning/trajectory_validation/deceleration`, then `/autoware/planning/trajectory_validation`, `/autoware/planning` and `/autoware/modes/autonomous` go to ERROR; `/system/operation_mode/availability` autonomous false; the hazard status emergency |
| 24.70 | `/system/fail_safe/mrm_state` MRM_OPERATING, behaviour EMERGENCY_STOP; `/system/emergency/control_cmd` jerk -1.5, -2.50 |
| 24.80 | the gate's output is the emergency stop's (-2.50, the open-loop velocity) |
| 25.20 | `autonomous_emergency_braking: aeb_emergency_stop` goes to ERROR (RSS distance 9.56 m) |
| 26.80 | `mrm_state` MRM_SUCCEEDED; 27.60 back to NORMAL |

- **The node and why.** The planning validator's trajectory checker
  (`min_lon_accel.threshold: -9.8`, `autoware_launch/config/planning/scenario_planning/common/planning_validator/trajectory_checker.param.yaml`)
  judged the planner's own stop trajectory invalid when it asked for more than 1 g. Its ERROR is
  linked through the graph into the autonomous mode's availability
  (`/autoware/modes/autonomous` takes `/autoware/planning`, which takes the trajectory
  validation), so the mode became unavailable and the MRM handler ran the emergency stop.
  `default_handling_type: 0`: the trajectory itself still went out; only the diagnostic acted.
- **The time.** From the validator's ERROR (24.50) to the emergency command (24.70) is 0.20 s; to
  the gate's output being the emergency stop (24.80), 0.30 s. E2's 0.2 s bound was about AEB.
- **E3** is moot as the trigger: AEB's ERROR came 0.6 s after the takeover and changed nothing
  (the command was already the emergency stop's).
- **Stock or ours.** Every link is stock Autoware 1.5.0: the checker's threshold, the
  validator's diagnostic, the graph's links (`autoware_launch/config/system/diagnostics/planning.yaml`
  and `autoware-main.yaml`; the profile's graph, `PROF/config/system/diagnostics/autoware-sim.yaml`,
  carries the same links), and the emergency stop's -2.5. Ours in the chain: the profile's
  MRM handler with the comfortable stop off, which picks the emergency stop over a softer one.

So in this scenario the safety chain inverts itself: the planner asks for a hard stop, the
validator calls the hard stop invalid, and the fail-safe that follows brakes at -2.50, below what
the controller was already commanding (-2.9 at 24.70). Nothing is changed here; the -2.5, the
validator's threshold and whether its deceleration check should end autonomous mode are the
user's call through 133.

## Draft upstream report (243, 2026-11-27; for the user to read before anything is posted)

Not posted. Proposed for autowarefoundation/autoware_universe (or autoware_launch, if the
maintainers place the configuration there). Facts from the runs above; the measurements come
from a simulator (Isaac Sim with scensim), stated as such.

> **Title:** A trajectory that brakes harder than `min_lon_accel` triggers an MRM emergency stop
> that brakes softer than the trajectory and the controller
>
> **Version:** Autoware 1.5.0 (autoware_universe 0.48.0), autoware_launch's default
> configuration for the files below.
>
> **What happens.** When the motion velocity planner inserts a stop for an object that enters
> the path at short range, the smoothed trajectory's deceleration can exceed
> `trajectory_checker.min_lon_accel.threshold` (-9.8 m/s^2). The chain that follows:
> 1. `planning_validator` publishes `trajectory_validation_deceleration` at ERROR
>    ("deceleration is too large").
> 2. The diagnostic graph links it to `/autoware/planning`, which `/autoware/modes/autonomous`
>    requires, so the autonomous mode becomes unavailable.
> 3. The MRM handler selects the emergency stop, and `mrm_emergency_stop_operator` publishes
>    `target_acceleration: -2.5`, `target_jerk: -1.5`.
> 4. `vehicle_cmd_gate` passes the emergency command instead of the controller's.
>
> The controller was commanding -2.9 m/s^2 and falling (its stop state holds -3.4), and the
> trajectory asked for -9 to -13 m/s^2. After the switch the vehicle is braked at -2.5 m/s^2
> until it stops. A hard stop is judged invalid, and the fail-safe that replaces it brakes
> softer than the stop it replaced.
>
> **Observed (simulation, one run, sim seconds).** Trajectory minimum acceleration -3.22 at
> 24.40 s and -11.18 at 24.50 s. `trajectory_validation_deceleration` ERROR at 24.50 s, the
> autonomous mode unavailable at 24.60 s, `mrm_state` MRM_OPERATING / EMERGENCY_STOP at 24.70 s,
> the gate's output the emergency stop's at 24.80 s. `autonomous_emergency_braking` reached
> ERROR at 25.20 s, after the switch. The vehicle struck the pedestrian (in an earlier run of
> the same scenario with the same chain, at 1.58 m/s).
>
> **Files (autoware_launch 1.5.0 unless stated).**
> - `config/planning/scenario_planning/common/planning_validator/trajectory_checker.param.yaml`:
>   `min_lon_accel.threshold: -9.8`
> - `config/planning/scenario_planning/common/planning_validator/planning_validator.param.yaml`:
>   `default_handling_type: 0`, `diag_error_count_threshold: 0`
> - `config/system/diagnostics/planning.yaml`: `/autoware/planning/trajectory_validation/deceleration`
>   under `/autoware/planning`; `config/system/diagnostics/autoware-main.yaml`:
>   `/autoware/modes/autonomous` requires `/autoware/planning`
> - `config/system/mrm_emergency_stop_operator/mrm_emergency_stop_operator.param.yaml`:
>   `target_acceleration: -2.5`, `target_jerk: -1.5`
> - `config/control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml`: `enable_cmd_limit_filter:
>   true`, `nominal.lon_acc_lim_for_lon_vel: [5.0, 5.0, 5.0, 4.0]`,
>   `nominal.lon_jerk_lim_for_lon_acc: [80.0, 5.0, 5.0, 4.0]`; the gate applies this filter to
>   the emergency command as well (`vehicle_cmd_gate.cpp`, `publishControlCommands`), so an
>   emergency stop target below -5.0 m/s^2 is not reachable with the default gate parameters.
>
> **With the emergency stop changed (simulation, same scenario).** With
> `mrm_emergency_stop_operator`'s `target_acceleration: -6.0`, `target_jerk: -12.0` and the
> gate's `nominal.lon_acc_lim_for_lon_vel` and `lon_jerk_lim_for_lon_acc` raised to 6.0 and 12.0
> below 20 m/s (all else default), the same chain raised the MRM (validator ERROR at 25.10 s,
> MRM at 25.30 s), the gate's output reached -6.0 at 25.60 s, the vehicle's measured
> deceleration passed -5.0 m/s^2 0.30 s after the switch, and it stopped without contact. With
> the default -2.5 it had struck the pedestrian at 1.58 m/s.
>
> **Question.** Is it intended that a trajectory braking harder than the checker's threshold
> ends the autonomous mode, and that the resulting MRM brakes at -2.5 m/s^2? If not, options
> include: not linking the deceleration check to mode availability (or linking it only when the
> trajectory is otherwise invalid), handling it with the last valid trajectory, or an MRM that
> does not brake softer than the current command.

## The fix: a -6 m/s^2 emergency stop (the user's choice (b), 2026-11-27; 243)

**What changes** (autoware_sim_vehicle 9254db7, not yet pushed; then the pins). On Autoware
1.5.0 the profile ships two copies of upstream files and makes each a launch argument:
- `mrm_emergency_stop_operator_param_path` (new) defaults to
  `PROF/config/system/mrm_emergency_stop_operator/mrm_emergency_stop_operator.param.yaml`:
  `target_acceleration: -6.0` (upstream -2.5), `target_jerk: -12.0` (upstream -1.5).
- `vehicle_cmd_gate_param_path` (already an argument) defaults to
  `PROF/config/control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml`:
  `nominal.lon_acc_lim_for_lon_vel: [6.0, 6.0, 6.0, 4.0]` (upstream [5.0, 5.0, 5.0, 4.0]) and
  `nominal.lon_jerk_lim_for_lon_acc: [80.0, 12.0, 12.0, 4.0]` (upstream [80.0, 5.0, 5.0, 4.0]),
  at the reference speeds [0.1, 0.3, 20, 30] m/s. Everything else is upstream's.

On 2.x both arguments keep upstream's files (the copies are 1.5.0's). Checked with `ros2 launch`
on a file holding the same `let`s and arguments: under 1.5.0 they resolve to the profile's
copies, under 2.1.0 to `autoware_control_config`'s gate file and `autoware_launch`'s operator
file, as before. The trajectory checker stays stock: the validator still ends the autonomous
mode on a stop past -9.8 m/s^2; what follows now brakes hard.

**Why the gate too.** The gate replaces the controller's command with the emergency one and
then still applies its limit filter to it (`vehicle_cmd_gate.cpp`, `publishControlCommands`,
`enable_cmd_limit_filter: true`). With upstream's gate, a -6.0 target would leave it as -5.0,
rising at 5 m/s^3. **The gate's filter bounds normal driving as well**, so its ceiling rises
from 5.0 m/s^2 and 5 m/s^3 to 6.0 and 12 below 20 m/s. The planner's own limits (the velocity
smoother's) still bound normal driving; the reruns check that its peaks stay under the old
ceiling.

**The jerk.** At -1.5 m/s^3 the operator would take 4 s to reach -6. At -12 it takes 0.5 s from
0, and 0.26 s from the -2.9 the controller was commanding in (c) at the takeover. Production
automatic emergency braking reaches full braking (about -9 m/s^2) in roughly 0.2 to 0.4 s, 20
to 40 m/s^3, so -12 is on the gentle side of that.

**Predictions for the reruns, (b), (c) and (d) on the fix** (the same testbenches, with the
system topics recorded as in the trigger run; written before any of them runs):
- G1: in each, the MRM is raised by the planning validator's deceleration check, as before, and
  the emergency command goes to -6.0 within 0.3 s of the takeover.
- G2: the gate's output follows it (-6.0, not -5.0), and the deceleration measured at the car
  (the derivative of `/vehicle/status/velocity_status`, and of the wheel speeds in
  `/scensim/wheels`) passes -5.0 m/s^2 within 0.5 s of the takeover.
- G3, (c): no contact. At (c)'s takeover the ego was at 5.5 m/s with about 5.5 m to the walker
  (from the -2.50 run: 5.5 to 1.58 m/s); at -6.0 after a 0.26 s ramp it stops in about 3 m.
- G4, (d): at best a stop just short; more likely a contact under 1 m/s. Its takeover came at
  4.84 m/s with about 2.2 m to the walker, and a -6.0 stop needs about 2.2 m.
- G5, (b): a contact under 1.5 m/s, or a stop just short; its takeover came 0.55 s before the
  contact, at about 3.4 m/s.
- G6: outside the emergency, the gate's command never exceeds 5.0 m/s^2 nor 5 m/s^3 in any of
  the three runs (normal driving stays under the old ceiling).

**Results on the fix (243, 2026-11-27).** Main 5cad4e9b (the pins), run from its gate's own
install; the three testbenches record the system side as in the trigger run. The runs, the
analysis script `fix190.py` and its output are on the NAS,
`home/2026-11-27 190 fix reruns (243)/` (with SHA256SUMS). "Measured" is the deceleration of
the car itself: the derivative over 0.1 s of `/vehicle/status/velocity_status` and of the
simulator's true ego velocity (the gap trace), up to just before any impact.

| | (b) clustering | (c) full CenterPoint | (d) UNKNOWN motion on |
|---|---|---|---|
| walk starts | 24.00 s | 23.70 s | 23.65 s |
| what raised the MRM | AEB, ERROR at 26.20 s | the planning validator, ERROR at 25.10 s | AEB, ERROR at 25.90 s |
| MRM takeover | 26.40 s, at 4.40 m/s | 25.30 s, at 5.45 m/s | 26.10 s, at 4.02 m/s |
| emergency command at -6.0 | 26.60 s | 25.55 s | 26.30 s |
| gate output at -6.0 | 26.65 s | 25.60 s | 26.35 s |
| measured, first past -5.0 | 0.25 s after the takeover | 0.30 s | 0.25 s |
| measured, peak (truth; reported) | -5.60; -5.56 | -6.89; -6.92 | -5.40; -5.35 |
| wheel slip ratio, peak | -0.079 | -0.371 | -0.070 |
| outcome | contact at 2.32 m/s, 3317.0 N*s | stopped at 26.35 s, no contact: passed | contact at 2.23 m/s, 3059.1 N*s |
| before the fix | contact at about 3.5 m/s | contact at 1.58 m/s | contact at 3.34 m/s |

Against the predictions:
- G1 holds for (c) and fails for (b) and (d). In (c) the planning validator raised the MRM as
  before (trajectory minimum -10.32 m/s^2 at the takeover). In (b) and (d) it did not fire:
  the trajectory's minimum at the takeover was -1.57 and -0.03 (only `obstacle_stop` acts for
  the UNKNOWN walker, with its stop point behind the ego), and the MRM came from autonomous
  emergency braking, 0.2 s after its ERROR. In all three the emergency command reached -6.0
  within 0.25 s of the takeover (it starts at -4.0 to -4.6 and ramps at -12 m/s^3).
- G2 holds in all three: the gate's output reaches -6.00 (not -5.0), and the car itself passes
  -5.0 m/s^2 0.25 to 0.30 s after the takeover. In (c) it peaked at -6.9 near the stop, with
  the wheels at -0.37 slip; in (b) and (d) the impact came before the full -6.
- G3 holds: (c) stopped without contact (at 26.35 s) and passed.
- G4 and G5 fail: (d) and (b) still struck, at 2.23 and 2.32 m/s, against under 1 m/s and
  under 1.5 m/s predicted. With the walker UNKNOWN nothing acts on it until AEB, 2.2 s after
  the walk began, with 4.0 to 4.4 m/s left and too little distance even at -6. The contact
  speed still fell by about a third against the runs before the fix.
- G6 holds for normal driving, with one qualification. With the MRM normal and more than 0.5 s
  from any change of its state, the gate's command peaked at 1.50 to 1.61 m/s^2 and, above
  0.3 m/s, at 5.00 m/s^3 in (b) and (d) (the controller's own command peaks at 5.0) and 2.19
  in (c): within the old ceiling. In the half second before the takeover, during the planner's
  hard stop, the gate passed -6.5 m/s^3 in (b) and (c), which the old gate would have cut to
  -5.0: the loosened ceiling acted there, on braking toward the walker.

**What the fix does, in short.** The emergency stop now brakes at -6 within a quarter second,
measured at the car. With the walker labelled PEDESTRIAN (c), that turns a 1.6 m/s contact
into a stop. With it UNKNOWN, (b) and (d), the stop starts too late for any deceleration the
MRM is allowed: the time is lost in perception and planning, before the MRM.

## Closing the fix: the project runs CenterPoint (the user's decision, 2026-11-27; 243)

The user closed the fix at the -6 m/s^2 emergency stop and chose CenterPoint for pedestrians.
This scenario needs a detector that labels the walker a pedestrian: with the default clustering
the walker is UNKNOWN, only `obstacle_stop` and, late, autonomous emergency braking act on it,
and even with the -6 m/s^2 emergency stop the ego still strikes it at 2.2 to 2.3 m/s ((b) and
(d) above). So the k9f project (`scenarios/projects/k9f_zones/testbench.yaml`) now sets
`lidar_detection_model: centerpoint` for its ego, beside `max_velocity: 11.11`, as a project
setting. The profile's default detector is unchanged. CenterPoint's cached engines need
TensorRT 10.8.0 (the host setting `autoware.tensorrt_lib`), and the card about 2 GB more.
