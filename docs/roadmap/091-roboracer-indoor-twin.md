# 091: A RoboRacer Indoor Twin on Isaac Sim

> **Tracked on GitHub:** [#66](https://github.com/NEWSLabNTU/scensim/issues/66) since the cutover (2026-12-03).

**Status**: opened 2026-11-20 (user). Design agreed in conversation; step 1, the design note, done 2026-11-20 (approved by 133): [roboracer-indoor-twin.md](../design/roboracer-indoor-twin.md); the reference stack for step 5 is f1tenth_system's `humble-devel` (133); a component sees the car's own sensors and, when it declares them, ground truth the user also measured on the real car (the user). Step 2 in progress (241); work items W1 to W23 below, registered 2026-11-20 (user). **On hold since 2026-12-02 (user)**: no new work starts until the user resumes it.

## Goal

A user with a RoboRacer (a 1/10 or 1/5 scale racing car) and a real indoor field builds a
twin of both on Isaac Sim, and runs their RoboRacer stack against it through scensim:

- **the field** looks and behaves like the real one: floor materials, friction, walls, cones
  and other objects;
- **the car** drives like the real one, from a vehicle model the user fits to measurements.

Success: the user's stack drives the twin with the same commands it sends the real car, and
lap times, speeds and stopping distances fall within the spread of the real car's, measured
the same way.

## The two decisions (user, 2026-11-20)

### The vehicle is a black box the user owns

The car's simulated control component (its speed controller, motor and steering servo) is
part of the user's RoboRacer stack, not of scensim. The user models it as a black box from
measurements on the real car (step responses, coast-down, braking, steering rate) and keeps
it in their own workspace. scensim provides the physics and a place to plug the component in.

- **What goes in**: the commands the real car's controller takes, typically speed or duty and a
  steering angle (`ackermann_msgs` on `/drive` in most RoboRacer stacks).
- **What comes out**: what PhysX needs every physics substep: a torque per wheel and the
  steering angle.
- **Where it runs**: inside the physics loop, as `sim_vehicle_ecu` does for the shipped cars
  (aib steps it every substep), not as a ROS node. A node would act a step late and break
  lockstep.
- **How it is found**: by name, from the user's workspace (a Python entry point, or an FMU
  through the powertrain slot `fmu` that `sim_vehicle_ecu` already reserves). scensim's
  repositories never hold a user's model.

A word clash to keep out of the docs: on a RoboRacer "ESC" is the electronic speed controller
(often a VESC). In scensim, `esc` is the brake module's stability control. The user's ESC is,
in scensim's terms, the powertrain.

### Detailed attributes live in the USD stage

Isaac Sim's editor is where users set a floor's material and friction and each object's
properties; that convenience is why they work there. So for an indoor field:

- **the USD stage is the source of truth** for per-object detail. scensim loads it and never
  overwrites what was authored in it;
- **the scenario file** stays about the scenario: entities, routes, start conditions, events.
  It does not set attributes per object;
- **Track C's records** (the surface file and the road record, roadmap 086) remain the source
  for generated outdoor maps and for anything CARLA must share. On an authored indoor stage
  they are optional overrides, and a run records which applied;
- **reproducibility**: every run records the hash of the USD it loaded (and of each layer it
  composed), so a result names the exact stage it ran on.

## What exists and what is missing

| | Today | Missing |
|---|---|---|
| the car's description | a spec (`vehicles/<car>.yaml`) in the user's testbench; generators make the catalog entry and the Isaac rig (`aib.gen --spec`) | own cars on Isaac: `testbench check` refuses them; small-scale cars untested (mass, wheelbase, timestep) |
| the car's control component | `sim_vehicle_ecu`: `ideal` and `ev` powertrains, chosen by name | a plug-in point for the user's model; `fmu` reserved, not built |
| the control stack | pilot kinds `launch` and `command` run the user's own stack | the vehicle interface speaks Autoware's topics; RoboRacer stacks use `ackermann_msgs` |
| the field | a map directory with its Isaac world, as the Haruna and Tsukuba courses have | loading an authored indoor stage as a map; recording its hash; the rule that authored attributes win |
| sensors | the spec's sensors, generated into the rig | RoboRacer's (a 2D lidar, an IMU, a depth camera, wheel odometry) checked against the real ones |

## Steps

1. **Design note** (no code): the plug-in interface (signature, units, the substep contract,
   reset on spawn, how it is named in `testbench.yaml`); USD as source (which attributes scensim
   reads, which it may set, the precedence with Track C's records, the hash); the vehicle
   interface for an `ackermann_msgs` stack; the measurement protocol (which runs on the real
   car, which quantities, the acceptance bands). Reviewed before step 2.
2. **The plug-in point** in `sim_vehicle_ecu` and aib: the user's control component loaded by
   name from their workspace and stepped every substep; `ideal` and `ev` move behind the same
   interface. Exit: a sample component in a test workspace, outside scensim's repositories,
   drives a shipped car identically to `ideal`.
3. **Own small cars on Isaac**: lift `testbench check`'s refusal; a RoboRacer spec as the worked
   example (geometry, mass, tyres from measurements); the physics timestep and solver settings
   a 1/10 car needs. Exit: the example car holds a straight line, turns at full lock and
   stops, steady at the chosen timestep. Open risks this step must answer (133's study, the
   user's approval, 2026-11-20):
   - PhysX's tyre model against foam and soft RC tyres;
   - jitter of a light car (forums suggest steps of 5-10 ms or smaller);
   - collisions with walls and cones: restitution and friction measured, not assumed.
3b. **Fitting**: a tool that fits the car's spec and the user's component from logged
   manoeuvres. It is scored by the long-horizon trajectory error from matched starts, not by
   one-step error. It starts with on-track identification (arXiv 2411.17508 fits a Pacejka tyre
   from on-track F1TENTH data in under a minute); fitting through a differentiable simulator is
   an option later. Identification runs come first (arXiv 2606.22062: a few identification
   rollouts close most of the gap). Randomisation, where wanted, only around the fit, in a band
   no wider than the real runs' own spread. Exit: the example car fitted from its logs passes
   M1 to M6's bands (validation level b, below).
4. **An authored indoor stage as a map**: a map directory whose world is the user's USD;
   authored attributes kept; Track C overrides applied only where given; the hash in the run's
   results. The stage is layered:
   - a visual layer from a scan (Isaac's NuRec Gaussian splats, or a mesh), with the raw scan
     kept beside it as evidence;
   - a physics layer of colliders authored in Isaac. It is required, since splats have no
     collision;
   - measured attributes (tilt-test friction, object masses) stored on the prims with their
     source;
   - `provenance.stage` hashes every layer.

   Exit: an attribute changed in Isaac's editor shows in the next run's behaviour and its
   recorded hash, with nothing else edited.
5. **The `ackermann_msgs` vehicle interface**: the topics a RoboRacer stack expects, offered by
   the vehicle side. Exit: an unmodified open RoboRacer stack drives the example car.
6. **The guide**: "A RoboRacer indoor twin", the design note's procedure (section 7: the map twin F1-F5, the vehicle twin V1-V4, joining them J1-J3), from the measurements to a run, with the
   fitting harness (measured responses against the simulated component's). It validates at
   three levels:
   - (a) the component alone: logged commands replayed against the logged VESC telemetry;
   - (b) the car: M1 to M6's bands;
   - (c) laps with the user's stack: M7.

   Two rules apply throughout:
   - **Session conditions**: battery voltage, floor state and tyre age, recorded with every run
     and every real log. The component may declare battery voltage as an input; a learned VESC
     model in the style of ANYmal's actuator net (arXiv 1901.08652) needs it.
   - **Friction measured two ways that must agree**: an inclined-plane tilt test of the tyre on
     the floor (ASTM G219 style) and M6's grip limit.

## Work items

The procedure the user follows is the design note's section 7 (map twin F1 to F5, vehicle
twin V1 to V4, joining them J1 to J3). These are the work items that give every procedure
step its tool or interface, and that close the gaps found so far (2026-11-20). Owner "open"
means not yet assigned; 133 assigns.

| # | work item | for | step | owner | state |
|---|---|---|---|---|---|
| W1 | the component interface in `sim_vehicle_ecu`, `Ecu` behind it, `ideal` and `ev` registered, declared truth (`TruthFeed`) | V3 | 2 | 241 | done 2026-11-20 (scensim 1b596d7: sim_vehicle_ecu 7bdcb8e, sim_vehicle_spec f96adf5, aib 7cf7905) |
| W2 | aib's `Vehicle.apply` calling the component; the Isaac exit check (a sample component from an outside workspace, byte-identical to `ideal`) | V3 | 2 | 241 | done 2026-11-20 (scensim 1b596d7: sim_vehicle_ecu 7bdcb8e, sim_vehicle_spec f96adf5, aib 7cf7905) |
| W3 | the testbench side: the pilot's `component:` key, the overlay workspaces on the world server's path, `testbench check`'s import and cost checks, the truth settings, the component's provenance | V3, J2 | 2b | 241 | done 2026-11-20 (scensim 749d5dc, pins 9300a5d: aib db5bf97, scensim_isaac_world 0715624; Isaac run with a workspace component passed) |
| W4 | the `fmu` component: an FMI 2.0 unit wrapped as one shipped component, for compiled models; its dependency decided | V3 | 2 | 139 | done 2026-11-21 (pins 68c76f99: sim_vehicle_ecu 3be6e52, aib 5daa8be, scensim_isaac_world f76a279). `component: fmu`, params name the unit relative to the spec and map its variables to the command, sensors, declared truth and the actuation (sim_vehicle_ecu `fmu.py`, README). The dependency: none. It is a standard-library FMI 2.0 co-simulation runner (ctypes); FMPy was weighed and not taken (its core needs 7 packages in Isaac's venv). Linux x86_64 units, one instance per car, so a batched host can loop them (092 S3). In Isaac's Python 3.12 it costs 7.5 us per step against 250 us at 240 Hz. Against FMPy 0.3.32 on Modelica Reference-FMUs v0.0.42 (archive sha256 b6b4a195...1e97): VanDerPol, 1000 steps, max difference 0; Feedthrough's Real, Integer and Boolean the same |
| W5 | own cars on Isaac: lift `testbench check`'s refusal; the rig made from a user's spec in the testbench | V1 | 3 | 118 | done 2026-11-20: the stack makes the rig (`state/vehicles/<car>/isaac/`), the ego drives it (the box shows); `testbench check` names every body a spec drives (`body:` and each of `bodies:`). Live on Haruna: an own copy of the Model 3 passed as the installed one, rigs equal but for identity (NAS `2026-11-20 091 W5 own car on Isaac (118)`) |
| W6 | a small-car example spec (1/10 RoboRacer class) and its refit of the full-size settings: PhysX slip denominators, `est_slip_offset`, sticky-tyre thresholds, suspension frequency, wheel inertia | V1, V4 | 3 | 118 | done 2026-11-20: `scenarios/projects/roboracer` (the spec, `tools/smallcar.py`, the refit and its reasons in its README); sim_vehicle_ecu 4f6cfd5 reads `est_slip_offset` from the spec's `min_active_slip_denominator`, aib 0a69293 caps the bump stop's engagement at half the travel (pins 9729cff6). The suspension is 5 Hz: at 3 Hz the static sag was 92 % of the travel and the results depended on the physics rate. At 5 Hz, 60 to 480 Hz agree within about 1 % on Isaac (NAS `2026-11-20 091 W6 RoboRacer refit (118)`); rerun 2026-11-23 at the lateral slip denominator 0.05 (W10; issue 100): launch and braking identical, the full-lock circles at 4 m/s +0.6 % radius and +1.5 % lateral acceleration, the rates still within about 1 % |
| W7 | the physics rate and solver for a light car: jitter tests at 100 to 600 Hz, the cost of each, the chosen default | V4 | 3 | 118 | done 2026-11-20: 240 Hz for a 1/10 car (`scenarios/projects/roboracer` README). Below 200 Hz its wheels slip against a wall they push on (0.16 to 0.33, against 0.02); above 240 Hz the results move by a few percent, at 1.4 ms per step per car (0.35 s per simulated s at 240 Hz). TGS kept. aib's acceleration (IMU, brake module) is a second difference of float32 positions per step, its noise about the rate squared (0.16 m/s^2 at 600 Hz). The cone's tip-or-carry is W9's (NAS `2026-11-20 091 W7 RoboRacer physics rate (118)`); rerun 2026-11-23 at 0.05 (W10): unchanged, 240 Hz stands (the wall slips at 60 and 120 Hz, holds from 200 Hz; the cone the same per rate) |
| W8 | the tyre-model risk: PhysX's tyre against foam and soft RC tyres, measured on M5 and M6; a decision to keep it, tune it, or take tyre forces from the component | V4 | 3 | 118 | done 2026-11-20: keep PhysX's tyre, tuned per axle (`scenarios/projects/roboracer` README, `tools/tyre_compare.py`). Against ForzaETH's identified F1TENTH tyres (NUC6, NUC7: rear about twice the front's cornering stiffness), one tyre for all four wheels (spec v2) misses M5's radii by up to 23 to 27 %; a stiffness and friction per axle comes within 5 to 7 %, and on Isaac (aib's per-wheel setters) within 4.5 and 1.8 %. Needs front and rear tyres in the spec (proposed to 133). Beyond the peak PhysX's curve stays flat (NAS `2026-11-20 091 W8 RoboRacer tyre model (118)`); rerun 2026-11-23 at 0.05 (W10): the per-axle fits' M5 radii 4.1 and 3.9 % rms against NUC6 and NUC7 (3.9 and 3.7 at 0.25), the decision unchanged |
| W9 | collisions with walls and cones: restitution and friction read from the authored materials, checked by drop and push tests | F3 | 3, 4 | 118 | done 2026-11-20: authored restitution and friction are PhysX's as authored (drop, slide, tilt within 0.01 to 0.02 at 240 Hz; `tools/contact_check.py`); a pair's friction is combined (`average` by default), so a measured pair value goes on both materials or with a combine mode (for W21). The car's body has no material (aib authors none): a wall at restitution 1.0 returns 0.41, 0.86 with a body material (proposed to 133: a body contact material in the spec). The cone tips above about mu 0.5 and rides below it at every rate; PhysX's defaults sit on that threshold (W7's flip) (NAS `2026-11-20 091 W9 RoboRacer walls and cones (118)`); rerun 2026-11-23 at 0.05 (W10): the car's impacts and the cone unchanged |
| W10 | the fitting tool: long-horizon trajectory error from matched starts; on-track tyre identification first; fits the spec's tyre and suspension values and a component's exposed `params`; randomisation bands from the real spread | V3, V4 | 3b | 118 | v1 done, with its limits stated (W10: findings, item 9): on the held-out p3 13 of 15 recovered, tyre stiffness within about 2 %, the front friction within 0.1 %, the rear friction flagged suspect when the friction pass's cost is over 1.0 (then 5 to 8 % low on p2 and p3), the latency within 10 ms, the mass at the 3 % edge from the unchanged mass stage. Next, v2 (the latency and mass stages) on a newly sealed p4, when real-car logs or the user ask for it; the real car's M6b runs are still to be collected |
| W11 | the validation harnesses: (a) component replay against logged VESC telemetry, (b) M1 to M6 against 5.3's bands, (c) lap comparison for M7; one report per twin release | V3, V4, J1 | 3b, 6 | open | |
| W12 | session conditions: a schema (battery voltage, floor state, tyre age) recorded with each run and each real log; battery voltage declarable as a component input | V2, J2, J3 | 2b, 6 | open | |
| W13 | the authored stage as a map (`authored: true`): the session-layer rule, the material and `scensim:surface` readers, Track C overrides only where given | F2, F3 | 4 | 243 | done 2026-11-21 (scensim_isaac_world 3314646 and f7f155a). Isaac exit (`spikes/authored_floor.py`): a field authored as in Isaac's editor, floor material at dynamicFriction 0.5 and 1.0, decided by the material both times; the aib car's friction-limited stop 4.36 and 8.10 m/s^2 (ratio 1.86, distance 12.62 and 7.13 m), the field's file untouched. It first worked end to end through the bridge on 2026-11-21, with W17's fix: the bridge's world file refused `authored` until then, and W13's exit drove IsaacWorld directly, not through the bridge |
| W14 | the layered stage: visual layer (NuRec splats or a mesh), evidence layer (raw scan), required physics layer; `scensim:source` on measured attributes | F2, F3 | 4 | 243 | done 2026-11-21 (scensim_isaac_world ac3f253, 54a4ae4; scensim: the map check's notes, design 3.1). The map check refuses a stage with no collider; world.yaml's `evidence:` and each measured attribute's `scensim:source` are hashed into provenance.stage (`evidence`, `measured`); an unsourced floor friction is a note. Isaac exit (`spikes/layered_field.py`): with and without a visual scan mesh 5 cm above the physics floor the car rests at z 0.00 and drives 5 m at z -0.003, so the mesh is never ground |
| W15 | `provenance.stage`: the sha256 of every composed layer and resolved asset, the overrides, the records; an unresolved dependency refuses the run | F5, J2 | 4 | 243 | done 2026-11-21 (scensim_isaac_world 2d113f5 and eaaa141; scensim `stage.py`): the world server writes `<state>/<map>/stage.json` at each authored load, the run puts it in `result.json`; file hashes cached by (path, size, mtime), the hashing time recorded |
| W16 | the map check: units and axes, no PhysX vehicle prim, every layer resolved and hashed | F5 | 4 | 243 | done 2026-11-21 (scensim_isaac_world 2d113f5; scensim `stage.py`): `testbench check` runs it on every `authored: true` map in a Python with pxr (Isaac's, this one, `python3`), a skip says so and why; the shipped CARLA maps are not authored and not checked (their `_physics.usda` and Town01.usd are metres and Z up) |
| W17 | the minimal lanelet2 loop generator, from the field's centreline or the occupancy map | F4 | 4 | 243 | done 2026-11-21 (scensim_isaac_world 8d29372, 8b05389; scensim: the bridge accepts `authored` and `evidence`, a test holds its world-file keys to the world server's). `python -m scensim_isaac_world.loop`: one one-way lane along a closed centreline (a CSV or a BasisCurves prim), its direction in the map's header, TransverseMercator at 0, 0 with the lat/lon synthetic (SSv2 takes no Local projector), and a flat point cloud of the lane, which SSv2's loader requires. Exit: SSv2 on Isaac on an authored field, the simple pilot routed 122 m round the loop's lanelets to its goal, passed |
| W18 | the `ackermann` and `vesc` vehicle-interface profiles, mirroring f1tenth_system `humble-devel` (`vesc_driver_node` topics, `/sensors/core` from the component's telemetry, the servo echo); `jazzy-devel`'s names checked | J1 | 5 | 241 | done 2026-11-20 (scensim f2808c0, pins 9b4e138: sim_vehicle_ecu 36972f4, aib 97ab2f0, scensim_isaac_world 1f37105; f1tenth's own vesc_to_odom read the twin on Isaac, speed and yaw rate within 1 % of the ground truth) |
| W19 | the RoboRacer sensors: a planar lidar profile (UST-10LX class) checked against real scans at known poses; the IMU; wheel odometry by `vesc_to_odom`'s kinematics | F5, J1 | 5 | 241 | done 2026-11-20 (pins dd126de: sim_vehicle_spec 69346ab, aib e620250 and 5520655 through 18d218e). The real scans wait for W22; the planar lidar was checked instead against a walled room's analytic distances, 1080 of 1081 beams within 1.5 mm. `sensors/core` runs at 50 Hz, the VESC's IMU in its own units. `/scan` comes at the frame rate (20 Hz under 20 Hz frames), not 40 Hz |
| W20 | the end-to-end exit: an unmodified f1tenth_system drives the example car in an example field | J1 | 5 | 241 | done 2026-11-21 (`scenarios/projects/roboracer` README, `tools/w20_run.sh`): f1tenth_system `humble-devel` and `jazzy-devel` as shipped, at the `vesc` level, drive the example car with the stand-in drive unit around a 12 m x 8 m walled room for 120 s on Isaac Sim 6.2, a wall follower standing in for the user's navigation (f1tenth_system has none), at 240 Hz physics and 20 Hz frames: 151.3 m at 1.26 m/s on both branches, the body at least 0.64 m from the walls, every node of the stack finishing cleanly; one run of seven, on humble-devel, had sparse scans from its start and drove into a wall (issue 099). `/odom` is within the stand-in's calibration: speed 1.2 % high, yaw rate v tan(delta) / L. Three findings: the stand-in's ERPM sign (issue 098, fixed: `erpm_sign`, -1 for humble-devel, +1 for jazzy-devel); vesc.yaml's node-scoped `wheelbase` outranks launch parameters (the guide's RoboRacer section); at 40 Hz frames the 40 Hz lidar's reads are short of a revolution (issue 099, fixed in aib 79d68cd: the stock lidar's 20 Hz tick had been left in place; now whole at 40 Hz frames), so W20 runs at 20 Hz frames, where `/scan` comes at 20 Hz. NAS `2026-11-21 091 W20 f1tenth_system on the twin (241)` |
| W21 | the guide, "A RoboRacer indoor twin": the procedure, the measurement protocol (tilt test, drop and push tests, M1 to M7), friction two ways, where Isaac's editor shows `dynamicFriction` and what it means here; from W9: a friction measured between two real objects is the pair's, and PhysX combines two materials' frictions (`average` when no mode is authored), so the guide has the user author the measured pair value on both materials, or set a combine mode and author each side to match | all | 6 | 243 | done 2026-11-21: docs/how-to/build-an-indoor-twin.md, with its figure (docs/figures/indoor-twin.typ); the steps whose tools are not built (the fitting tool, the harnesses, the session record) are described as done by hand against the bands |
| W22 | real data for the worked example: a RoboRacer and an indoor field to log M1 to M7 and scan F1. A lab team runs RoboRacers, but we have no access for now (the user, 2026-11-20): features first, real data later | V2, F1 | 3b to 6 | the user | deferred |
| W23 | the synthetic stand-in while W22 waits: "real" logs made by a deliberately perturbed copy of the twin (tyre, mass, component parameters, latency, noise); the fitting tool must recover the perturbation, and the harnesses must pass and fail where they should. Kept afterwards as a regression test | V2, V3, V4 | 3b, 6 | 118 | done 2026-11-21 (`scenarios/projects/roboracer` README, `tools/w23_regression.sh`): the protocol (M1 to M6, plus M1c for the current limit), a stand-in VESC component, the generator writing the real car's rosbag2 with the truth sealed, the 5.3 harness (W11 (b)'s first cut), the session file (W12's first cut). Blind: p1 (all in the model) is recovered 15 of 15 within tolerance and the fitted twin passes 108 of 110 bands (unfitted 38); p2 (latency jitter, a 5 mm reference) shows the degradation: the latency biased +6 ms, and the twin in the loop bending the tyres to pass 102 of 110 bands. vesc_msgs from f1tenth/vesc 153998d. NAS `2026-11-21 091 W23 synthetic stand-in (118)`; its results are superseded by W10's method v1 at the new denominator (W10: findings, item 9) |
| W24 | the spec's contact properties, optional (absent: today's behaviour, every spec_hash unchanged): per-axle tyres (`tires.front`, `tires.rear`: friction and stiffness, W8) and the body's contact material (`body.contact`: restitution, friction, combine mode, W9), applied by aib's rig at creation and by the surface layer per wheel; CARLA maps per-axle tyres per wheel and names `body.contact` as not applied (refusing it would fail generation for every spec that sets it); 241 reviews the format | V1, V4, F3 | 3 | 118 | done 2026-11-20: optional `tires.front`/`tires.rear` and `body.contact` (sim_vehicle_spec 01797ee, aib 441a883, sim_vehicle_ecu 3e5dd52, scensim_isaac_world e3b4a33; pins 3accb188); every shipped hash and rig unchanged, the Model 3's steptest identical. CARLA takes the tyres per wheel and names `body.contact` as not applied: `testbench check` notes it, the stack's start names it, and `provenance.not_applied` keeps it. On Isaac the spec-written NUC7 fit equals W8's setter run exactly. Follow-up: scensim_carla_world to log the 0.9.16 file's not_applied |

Order: W3, then W5 to W8 (the car on Isaac) beside W13 to W17 (the field), then W10 to W12
(fitting and validation), then W18 to W20 (the stack), then W21. W22 gates the real-data checks
of 3b to 6; until then W23 stands in for them.

### W23 and W10: the plan (118, 2026-11-20)

The rule: the synthetic logs have the format the real logs of W22 will have, so W22 later
swaps data, not code. The stand-in's pieces, in order:

1. **The protocol.** The manoeuvres of design note 5.2, M1 to M6, as a file of VESC command
   sequences (motor speed, current or brake, and servo position, over time). The real car runs
   them with a small driver node publishing the same commands, and the generator below runs
   them too.
2. **A stand-in component.** A VESC drive model with its parameters exposed in `params`:
   - the motor's ERPM per m/s, its current limits and its speed loop's gains;
   - the servo's gain and offset, and its rate;
   - the command latency.

   It lives in `scenarios/projects/roboracer` as an example of a user's component, not a
   shipped one (091 leaves the car's model to the user).
3. **The generator.** It drives the twin on Isaac through the protocol, from aib's vehicle and
   the component with no ROS, as `tools/smallcar.py` does. The perturbed copy changes the tyres
   per axle (W24's keys), the mass, the component's parameters and the latency. It writes each
   repetition as the real car's rosbag2 (sqlite3):
   - the commands;
   - `sensors/core` (vesc_msgs);
   - `sensors/imu/raw`;
   - the reference pose, with the reference's noise.

   Beside each bag goes a session file: the manoeuvre, its condition and repetition, the battery
   voltage, the floor, the tyre age, and the reference's kind and noise. That file is the first
   cut of W12's schema. The repetitions differ by their noise seeds, five per condition, as 5.3
   asks.
4. **The quantities and the bands.** These read bags, real or synthetic, and give M1 to M6's
   quantities and 5.3's verdict per quantity and condition: the first cut of W11 (b).
5. **The fitting tool (W10).** It reads the same bags and the same session files. Tyre
   identification comes first, from M5 and M6, through `tools/single_track.py` and
   `tools/tyre_compare.py` (W8). Then the mass, the component's parameters and the latency are
   fitted by the long-horizon error from matched starts, on Isaac.
   **The drift rule** (133, 2026-11-21, from W23's p2): the tool reports each parameter's drift
   between the stage fit and the refined fit, and flags any parameter the refinement moves
   beyond its stage estimate's interval. A pass with flagged parameters is not a good fit: it
   says the model cannot hold the car, and the parameters are bent to make up for it.

### W10: findings (118, 2026-11-22)

What W10's first runs showed, on W23's stand-ins (p1, p2), and what changed because of it:

1. **The latency is not identifiable from the twin's cost.** At the stage's tyres the cost
   falls steadily with latency for p1 (2.666 at 24 ms to 3.089 at 54 ms, no minimum inside) and
   is flat for p2. With the tyres refitted at each latency it is flat for both (p1 0.013 to
   0.022 from 24 to 54 ms). The twin prefers a latency far from the drive unit's replay (p1's
   42 +- 1 ms), making up for the tyres. So the latency comes from the drive unit's stage and is
   held in the refinement.
2. **The twin's cost has a valley** along the rear stiffness against the rear friction: p1's
   refitted end points run from (rear stiffness 17.8, friction 1.08) at 24 ms to (14.7, 1.31)
   at 54 ms, against the stage's (20.57, 0.896). A refinement with both free slides along it.
   W23's p2 rear friction at 0.717, below what its logs show, and the 54 ms point are its
   examples. The refinement now changes only what the stages leave open, and the tyres are fitted
   axle by axle from the manoeuvre that shows each: the stiffness from the linear range, the
   friction from the limit.
3. **The stage's interval was about 50 times overconfident.** The jackknife gave the rear
   stiffness +-0.13 %; against known tyres the stage's estimate was 5 to 15 % off on the
   stiffness and 5 to 12 % on the friction. Three causes were found and fixed:
   - PhysX adds the lateral slip denominator to the contact's speed (`computeLateralSlip`), so
     the twin's force per slip angle was the tyre's times v / (v + 0.25), 0.80 at 1 m/s. The
     RoboRacer's denominator is 0.05 now (the user's decision); its circles moved under 1.5 %.
   - In the synthetic reference pose the path led the heading by half a physics step, so the
     sideslip read from it was r dt / 2 short (9 % at small slip). twin_runs.py writes the
     heading half a step on; a real car's pose has no step (issue 104).
   - The tyre stage now inverts PhysX's own tyre (the Michigan model, with the denominator and
     the lateral load transfer) instead of a curve measured at one stiffness. On a real car it
     fits PhysX's tyre parameters, not the real tyre's, and its residual per manoeuvre is the
     model-form error.
4. **The rear's limit was never in the logs.** On a car that understeers, M6's slide is the
   front's. M6b (a brake in a turn) brings the rear to it, and the real car's M6b runs are still
   to be collected.
5. Two Kit instances hung on GPU memory when 8 to 10 ran at once; each twin run now has a time
   limit and one retry.
6. **p3, the blind check.** Drawn by `tools/draw_perturbation.py` on 2026-11-22 for W23's
   regression at the new denominator (118's `isaac-ex/w23reg3`), sealed before any fit; its
   file's sha256 is `1f33818133e947aa22e428695a016fe31673f2a0c973a9b7b75ad070917ebb9f`, so the
   truth the recovery check reads can be checked against what was drawn.
7. **The development set and the test.** p1 and p2 are the development set: the method was
   tuned on them, and their truth is in the repository. p3 is the only held-out test. Changes
   made after seeing a development result, with the date:
   - 2026-11-22: M5 gives the sideslip at the reference. p1 at the new denominator showed the
     stiffness pass, on the circles' radius and yaw rate alone, moving the rear stiffness from
     the stage's 19.91 (truth 19.30) to 25.40: those see only the balance of the two axles'
     stiffness. The sideslip is the rear's own slip. p1's run without it is kept beside the
     rerun (`p1_before_sideslip`).
   - 2026-11-22: a friction the logs leave unidentified starts the refinement at its lower
     bound. With the sideslip, p1's stiffness came within 2 % and its front friction within
     0.3 %, but the rear friction stayed at the stage's meaningless 2.12 (truth 1.19): above the
     limit the twin's cost is flat in it, and M6b is most sensitive just above the bound.
   - 2026-11-22 (133): a refined parameter counts as identified only if the twin's cost pins
     it: probed at -/+10 % around the best, the cost must rise on both sides by more than the
     search's resolution. A friction that fails is reported as at least its lower bound, with
     the note that M6b did not constrain it.
8. **Method v1, frozen for p3 (2026-11-22).** p3 is fitted with exactly what is committed. Two
   known gaps, recorded before its fit:
   - The drive unit's stage can put the latency 10 ms short (p2: 20 ms, truth 30, with jitter
     the model does not hold). The refinement holds the latency, so the gap stays.
   - A biased friction minimum. The probe tells a pinned parameter from a flat cost, not a
     biased minimum from the true one: p2's rear friction is pinned at 0.92 (truth 1.0), most
     likely bent by the latency gap through M6b's brake timing. The warning sign is the friction
     pass's residual, its best cost: above 1.0 (the M6 and M6b quantities on average at their
     band's edge), a refined friction is reported as suspect. p1 at 1.52 (its rear friction stuck
     at the stage's value, before the lower-bound start) and p2 at 1.76 are both above.
   Fixing the latency stage is method v2, tested on a newly sealed p4, so p3 stays a clean test
   of v1.
9. **Method v1's results (W23's regression at the new denominator, 118, 2026-11-23).** Refined
   against the truth, error per parameter; the bands are design note 5.3's over 142 quantities:

   | | front stiffness | rear stiffness | front friction | rear friction | mass | latency | recovered | bands: twin, stage, refined |
   |---|---|---|---|---|---|---|---|---|
   | p1 (development) | -2.3 % | -0.4 % | +0.3 % | -1.9 % | -0.4 % | +4 ms | 15 of 15 | 40, 100, 135 |
   | p2 (development) | +0.6 % | +1.3 % | -1.8 % | -7.9 % | -0.8 % | -10 ms | 13 of 15 | 53, 102, 133 |
   | p3 (held out) | -1.7 % | +2.2 % | +0.04 % | -5.7 % | -3.06 % | +4 ms | 13 of 15 | 47, 89, 133 |

   The friction pass's best cost was 1.28, 1.76 and 2.22: the warning (over 1.0) fired on all
   three, rightly on p2 and p3 and falsely on p1, so it is conservative. p3's reveal matched its
   committed sha256. The mass misses p3's 3 % tolerance by 0.06 points; the mass stage is W23's,
   unchanged.

The exit (133, 2026-11-20):
- The fit recovers each deliberate perturbation within a stated tolerance: the tyre per axle,
  the mass, the component's parameters, the latency and the noise.
- The harness fails the unfitted twin where the perturbation shows, and passes the fitted one.

The bags need f1tenth's `vesc_msgs` in the ROS environment that writes and reads them, as the
user's own stack has it.

### W12: the plan (241, 2026-11-28; before any code, for 133)

What exists: W23's `session.yaml` (`tools/twin_runs.py` writes it, `tools/bags.py` and
`protocol/quantities.py` read it) carries a free-form `session` mapping (`battery_v`, `floor`,
`tyre_age`) with no schema and no check. The VESC stand-in has the battery as a fixed parameter
(`battery: 7.9`). A component can declare ground truth (`truth = (...)`, `TRUTH_INPUTS`,
delivered by a `TruthFeed`), but nothing about the session. A sim run's record (`result.json`,
`provenance`) has no session conditions.

*1. The schema* (`scensim.session`, pure: stdlib and yaml). One file per run or per real log,
`session.yaml`, version 1:

    schema: scensim.session/1
    recorded: {by: "<who>", at: "<ISO time>"}
    battery:  {voltage_v: 7.92, measured: "at rest, before the run"}   # or nominal / synthetic
    floor:    {surface: "<the stage's scensim:surface or material>", state: clean,
               note: "swept 10:20"}                    # state: clean | dusty | damp | wet | other
    tyres:    {set: "front-A rear-A", age: {runs: 14, distance_m: 2300}, since: 2026-11-20}
    ambient:  {temperature_c: 21.5}                    # optional
    notes: ""

- Each field has its unit in its name and a stated source (`measured`, `nominal` or
  `synthetic`). Every key is listed with its meaning by `scensim session keys`; an unknown one
  is refused by name, as `road_detail`'s are.
- The run's own fields (manoeuvre, condition, repetition, reference, rates, truth sha256) stay
  in the run file beside it. They are the protocol's, not the session's.
- W23's files (`format: "scensim 091 W23 run, version 1"`) are refused by name, with the fix:
  `scensim session migrate <dir>` rewrites them, keeping every value (the project's no-shims
  rule: no silent reading of the old form).

*2. Recorded with every run and every real log.*
- A sim run: `session:` in `testbench.yaml`, per testbench with a per-run override, checked by
  `testbench check`. The run writes it to `<run>/session.yaml` and its hash to `result.json`.
  With none given, the record says so: `session: null`, never a default made up.
- A real log: the `session.yaml` beside the bag, written by the user (a template from
  `scensim session new`). `bags.py` and the fitting tool read it through the schema.
- The run tables (`compare_runs.py`, W11's verdicts) carry the session's battery, floor state
  and tyre age beside each run.

*3. Battery voltage as a component input* (sim_vehicle_ecu, aib).
- Next to `TRUTH_INPUTS`, `SESSION_INPUTS = {"battery_v": "V: the pack's voltage at the
  session's start"}`. A component declares `session = ("battery_v",)` and gets
  `sensors.session`, a mapping of the declared names only. It is a constant for the run.
  `Sensors` gains the field, None for a component that declares nothing, so existing components
  run unchanged.
- aib hands the run's session values to the component (through the ego config's `component`,
  as `truth` settings are). A component that declares `battery_v` on a run whose session has no
  battery voltage is refused at `testbench check`, with the key to add; an unknown name is
  refused, as an unknown truth input is.
- The VESC stand-in (`roboracer_vesc`) declares `battery_v`. Its `battery` parameter retires
  and is refused by name, naming `session.battery.voltage_v` (no shims). The fitting tool then
  fits each run with that run's voltage, not one constant.

*Exit checks:*
- E1, the schema (unit tests):
  - a valid file loads;
  - `keys` lists every field;
  - an unknown key, a missing unit and a bad state are each refused by name;
  - a W23 file is refused, naming `migrate`, and `migrate` on the W23 regression's sessions
    keeps every value (a round trip).
- E2, a sim run (scensim tests, no Isaac): a testbench with `session:` writes `session.yaml`
  and the hash; without it, `session: null`; `testbench check` refuses a malformed one.
- E3, the input (sim_vehicle_ecu and aib tests):
  - a test component declaring `battery_v` gets the session's value at every step;
  - one declaring nothing gets None;
  - an unknown name, and a declared input with no value in the session, are refused, naming
    the fix.
- E4, the VESC stand-in: with the same duty command, 7.4 V against 8.4 V gives motor current
  and steady ERPM in the ratio the model says (within 1 %); its tests pass.
- E5, the regression on Isaac (118, GPU; `tools/w23_regression.sh`):
  - with the sessions migrated, p1 is still recovered 15 of 15 and the fitted twin passes the
    same 108 of 110 bands;
  - a new perturbation, p3, whose repetitions differ in battery voltage (7.4 to 8.4 V, each
    recorded in its session): fitted with each run's voltage, the component's parameters are
    recovered within tolerance; fitted with one fixed 7.9 V, they are not (or the drift rule
    flags them). That shows the input matters.
- E6, the guide: `docs/how-to/build-an-indoor-twin.md`'s session record changes from "by hand"
  to the template and the check.

*Repositories:* sim_vehicle_ecu and aib (the input), then the cascade; scensim (the schema, the
testbench key, the record, the CLI, the project's tools, the docs). One gate at the end, with
E5's runs on 118 before landing.

*Open, for 133:*
1. A constant per run, or the voltage as a time series (the real VESC's `voltage_input` sags
   under load)? The plan is a constant: the sag is the component's to model, from the start
   voltage.
2. Retire `roboracer_vesc`'s `battery` parameter (refused by name), as planned, or keep it as
   the value when no session input is declared?
3. The floor states (clean, dusty, damp, wet, other) and the tyre age's unit (runs and distance;
   hours?): the user's to confirm, as the guide's measurements.
4. E5's p3 costs Isaac runs on 118 (about the W23 regression's length, twice). In this item, or
   after it?

### W12: E5 and the separating run (2026-11-29)

W12 cleared by the separating run (118, 2026-11-29): with and without W12 the results are the
same. The bar on 6.2 is W10's method v1 (2026-11-23; p1 15 of 15, 135 of 142). Main since then
misses p1's friction in the refinement (front -21 %), and the stage fit moved by issue 108's
1.154 as intended; under investigation (241).

- The records: NAS `2026 SSv2 on CARLA/2026-11-29 W12 E5 regression on Isaac 6.2 (118)`, `.../2026-11-29
  W12 separating run, main 826451f5 on Isaac 6.2 (118)` and `.../2026-11-23 091 W10 method v1 (118)`.
- The stage's p1 front friction was 0.7604 under v1 (truth 0.6796, x 1.119) and is 0.6638 at
  826451f5 (x 0.977): a ratio of 1.146, issue 108's (aib ff5e72b) 1.154. The refinement then
  takes it to 0.535 at a cost of 14.45, where v1's took 0.760 to 0.681 at 1.28; the worst bands
  are M6b's braking in a turn and M6's lateral acceleration at the slide.
- Next (133): probe A, the twin at p1's truth against the same real logs, to tell a twin that
  differs from its generator from a refinement that trips on the stage's other misfits.
- Probe A's answer (241, 2026-11-29): the twin at p1's truth costs 1.36, a minimum; main's
  refinement had settled in a false valley at 14.45. Issue 215: the refinement now lays a
  coarse grid over the frictions before Nelder-Mead. Judged on p1, p2 and E5's p3, it recovers
  p1's front and leaves p2 unchanged; p1's rear stays unidentified above its truth, and p3's
  front absorbs the stage's mass and latency misfits (issue 215, "Limits found, not fixed").
- For W11 (b): M6b's `sideslip_peak` band fails at the truth. Probe A (241, NAS home
  `2026-11-29 W12 probe A twin at p1 truth (241)`) ran the twin at p1's sealed values against
  real_p1 and passed 138 of 142 bands; the four failures are `sideslip_peak` on both sides at
  both speeds, the twin low (side 1 at 3.0 m/s: 0.0458 against [0.0761, 0.162]). The real
  logs are five noisy repetitions and the twin one, without noise, so the band's width or the
  quantity's estimator, not the twin, is to be checked.
- W11's `sideslip_peak` studied (241, 2026-11-29; CPU, the existing logs; NAS home
  `2026-11-29 091 W11 M6b sideslip_peak study (241)`): the estimator, not the band or the twin.
  It took the largest angle of a 0.1 s chord of the reference's path from its heading, above
  0.3 m/s. The reference's noise (p1: 2 mm, 3 mrad at 120 Hz) biases that peak upward, most
  where the chord is short: every real run's peak came from the slow tail (0.33 to 1.06 m/s),
  the twin's noise-free peak at 2.1 to 2.5 m/s. The twin at p1's truth with p1's noise added
  read 0.04 to 0.06 rad higher and fell inside the real band in 62 to 83 % of 300 seeds.
  - *The proposed estimator*: the velocity is the slope of a least-squares line through the
    positions over +/- 0.1 s, the heading the mean yaw over the same window, and the peak is
    taken only above `SIDESLIP_MIN_SPEED_FRACTION` (0.5) of the condition's speed. Its noise
    bias is +0.001 to +0.002 rad on p1. Against real p1, the twin at the truth passes 4 of 4
    bands, against 0 of 4 before; the unfitted twin, the stage fit, main's false valley and
    issue 215's p1 (rear friction 2.44 against the truth's 1.19) each still fail 4 of 4.
  - *p2 and p3* (before their truth twins): the noise bias falls from +0.057 to +0.127 rad
    to -0.001 to +0.007 at p2's 5 mm, and from +0.016 to +0.047 to -0.002 to +0.002 on p3; the
    real bands narrow (p2 0.23 to 0.49 rad before, 0.13 to 0.32 after). p2's refinements pass
    at 2.5 m/s and read high at 3.0 m/s; the unfitted twin passes 3 of 4 on p2.
  - *The truth twins* (118, scensim 826451f5 + b54e075c + 5496d617, M6b only, no noise; NAS
    `2026 SSv2 on CARLA/2026-11-29 091 W11 truth twins p2 p3 (118)` and `.../2026-11-30 091
    W11 p2 truth twins seeds 1-3 (118)`). p3's at seed 0 passes 4 of 4 with the estimator
    (main's 0 of 4). p2's at seed 0 fails as written, 3 of 4: side -1 at 2.5 m/s reads
    0.1498618 against a band from 0.1498846. Under the rule fixed before the next runs ("W11:
    p2's truth twin, three more seeds"), seeds 1, 2 and 3 pass 12 of 12 with the estimator,
    no condition out in all three (main's 0 of 12), so it lands with p2's first fail noted.
    The tightest margin is that same cell: about 0.150 at every seed (0.1504, 0.1503, 0.1500;
    sd 0.0002 to 0.0007 in each condition) against the 0.1499 edge, the real runs' mean
    0.1643; the twin reads low there, not by its seed.
  - *p2's `heading_change_braking`* (the estimator does not compute it): 0 of 4 at seed 0,
    7 of 12 at seeds 1 to 3, every miss low; sd 0.024 to 0.028 and the mean 0.023 to 0.028
    under the real mean in each condition, which fits neither a jitter draw nor a fixed gap as
    predicted; reported, it decides nothing. Seed 2 reads about 0.04 under seeds 1 and 3 in
    all four conditions at once, which independent per-run draws would not give; possibly
    the kind of issue 213 (adjacent seeds sharing draws), unchecked, no new work.
  - *Then*: the estimator lands alone, gated. The W10 and issue 215 judge results predate it:
    the friction pass's cost reads this band, which now separates rear frictions, so W10 is
    re-judged after the landing as its own step, with its predictions fixed first.
  - *Open*: the real car's (W22) own reference noise. The window and the speed floor were set
    on p1's 2 mm and checked at p2's 5 mm.

### W11: p2's truth twin, three more seeds (241, 2026-11-30; predictions before the runs)

The proposed `sideslip_peak` estimator (a least-squares line through the pose over +/-0.1 s,
the peak above half the condition's speed) sits on the local branch `w11-sideslip` (tests
4c40d1ba, fix 9d4037d4, note 21c75d42), unlanded. Its last check was the twin at p2's and
p3's sealed truth against real_p2 and real_p3 (118, NAS `2026 SSv2 on CARLA/2026-11-29 091
W11 truth twins p2 p3 (118)`: scensim 826451f5 + b54e075c + 5496d617, M6b only, one
repetition, master seed 0, no noise). With the estimator, `sideslip_peak` is in band in 4 of
4 for p3 and 3 of 4 for p2 (main's: 0 of 4 for both). p2 fails as written: side -1 at 2.5
m/s gives 0.1498618 against a band from 0.1498846. And `heading_change_braking`, which the
estimator does not touch, is out in 4 of 4 for p2 (in 4 of 4 for p3).

*What is already known* (CPU, from those records):
- In each of p2's four conditions the twin's `heading_change_braking` is 0.017 to 0.022 rad
  below the real runs' mean (z -1.9, -1.9, -2.0, -4.1 against their spread). p3's twin is
  within 0.004 of its real mean in all four.
- The reference's noise cannot account for it: the yaw is read at the braking segment's two
  ends, and p2's noise (5 mm, 5 mrad) added to the twin's own streams (200 draws) moves its
  mean by under 0.001 and spreads it by 0.0074. `twin_runs.py` adds the noise to the logged
  streams only (826451f5, lines 190 to 221), never to the control loop.
- The twin and the real runs share the tree and the parameters; they differ in the master
  seed (0 against the sealed 24), so in every jitter draw (`latency_jitter` 0.01 s, p2 only),
  and in the noise, which the kit leaves out.

*The runs.* Three more p2 truth twins, the same tree and Isaac host as the first (118, GPU0),
the same kit with `twin_runs.py --seed` passed through, M6b only, one repetition each, master
seeds 1, 2 and 3: 12 runs, 3 a condition. Each
is scored against the real p2 bands with 9d4037d4's `quantities.py`, and with f758f220's for
reference.

*What each cause predicts.*
- (J) The first twin's jitter draw. A run's seed sets its own draws, so the 0.02 rad offset
  changes from seed to seed: per condition, the three new values spread by 0.006 or more (sd),
  their mean lies within 0.010 of the real mean, and 6 or more of the 12 are in band, with
  misses on either side.
- (G) A gap between the twin and the real runs at p2's truth. The offset stays: per
  condition the three values spread by 0.004 or less, every one of the 12 lies below its
  band, and the mean offset is -0.015 to -0.025 rad in each condition.
- (B) The band's width from five real runs. As (J) for the twin's values (near the real
  mean, misses on either side); twin runs alone cannot tell (B) from (J), since both say the
  first miss was not systematic. Telling them apart takes more real repetitions, which is a
  separate ask.
- `sideslip_peak`: under (J) or (B), 10 or more of 12 in band with 9d4037d4, and main's
  0 of 12; under (G), the side -1, 2.5 m/s cell at or under its band's low edge in 2 or more
  of 3.

*The decision rule* (fixed before the runs):
- Land the estimator, with p2's first fail noted as it stands: `sideslip_peak` with 9d4037d4
  in band in 10 or more of the 12, and no condition out in all three. The
  `heading_change_braking` result does not block it (the estimator does not compute it); it
  is reported, and a (G) result opens its own issue.
- Hold W11: `sideslip_peak` in band in 9 or fewer of the 12, or one condition out in all
  three seeds.
- Narrows the cause only: whether `heading_change_braking` reads (J or B) or (G). A result
  that fits neither (for instance a spread over 0.004 with every value below its band) is
  reported as such and decides nothing beyond the two rules above.

### W10 re-judged with the W11 estimator (241, 2026-11-30; predictions before the runs)

W11's `sideslip_peak` estimator is on main (881d4058). The friction pass's cost reads M6b's
bands, so issue 215's judge (on 826451f5 plus the grid, "The judge run") is repeated on it,
with nothing else changed.

*The runs.* Issue 215's `gridjudge.sh`, on a tree at 881d4058, newslab-server-241, GPU 1,
nice 10: only the friction passes (`--only M6,M6b --anchor 0 --max-evals 30 --grid 4`),
from the same `fit_<p>_stiffness.yaml` files, against the same real logs (p1 and p2 from
118's separating run, p3 from E5). Then the twin at each result over all manoeuvres, its 142
bands, and `check_recovery.py` against the sealed truth (friction tolerance 5 %).

*What is already known* (CPU, before the runs): 215's three refined twins rescored with
main's quantities, the real bands recomputed from the same real logs:
- p1 (rear friction 2.439, truth 1.1913): 132 of 142 (132 before). `sideslip_peak` out in
  4 of 4, the twin low (side 1 at 3.0 m/s: 0.0322 against [0.0441, 0.0547]), where the twin
  at p1's truth passes 4 of 4 (W11). A rear above its truth now costs in M6b.
- p2 (rear 0.9839, truth 1.0): 135 (135). `sideslip_peak` passes at 2.5 m/s and is out high
  at 3.0 m/s on both sides (0.334 against [0.2531, 0.3153]).
- p3 (front 0.8694, truth 0.8022): 124 (121). `sideslip_peak` 4 of 4 in band;
  `heading_change_braking` out high at 3.0 m/s on both sides.

*Predictions* (each judged as written):
- P1. p1's rear friction is constrained by the probe (the cost rises by more than the
  search's resolution at both -10 % and +10 %), and recovered within 5 % of 1.1913.
- P2. p1's front stays recovered (within 5 % of 0.6796), and the pass's best cost is under
  215's 1.98.
- P3. p2's two frictions stay recovered (within 5 % of 0.95 and 1.0), the rear above 215's
  0.9839.
- P4. p3's front stays a miss, over +5 % against 0.8022, and its rear stays recovered: the
  front absorbs the stage's mass and latency misfits (issue 215), which this estimator does
  not touch.
- P5. Bands of 142 for the twin at each result: p1 136 or more, p2 135 or more, p3 124 or
  more.

*What follows* (fixed before the runs):
- P1 holds: issue 215's first limit ("a rear friction above its truth is not identified")
  is recorded as lifted by the estimator for p1, and W10's v1 table gains a row for this
  judge. P1 fails: the limit stands as written, and the result is reported, nothing changed.
- P4 holds: p3's front stays W10 v2's (the latency and mass stages), as now. P4 fails (the
  front recovered): reported as such; p3 stays the held-out test of v1 and v2 is still due.
- No code changes in this step whatever the result. A miss is reported as a miss.

*The results* (241, 2026-11-30, 12:19 to 15:07 CST; NAS home `2026-11-30 W10 re-judge with
the W11 estimator (241)`, SHA256SUMS). The tree was scensim ebb21932 (881d4058's code), with
the install of the gate tree of 1177b8ab (its code equal to 881d4058's: range-diff "=" for
every commit) sourced read-only. `rejudge.sh` is 215's `gridjudge.sh` with the tree, the
install and the output moved, and one check changed: GPU 1 carried other users' jobs, so
the run needed 12 GB free on it instead of no other process. No retries, no time-outs.

| | front friction | rear friction | best cost (215) | bands of 142 (215) |
|---|---|---|---|---|
| p1 | 0.7019, +3.3 %, ok | 2.294, +93 %, miss | 2.007 (1.98) | 131 (132) |
| p2 | 0.9523, +0.2 %, ok | 0.9933, -0.7 %, ok | 1.126 (1.25) | 133 (135) |
| p3 | 0.8371, +4.4 %, ok | 0.9337, +3.0 %, ok | 0.362 (2.16) | 132 (121) |

The probe constrained every friction, p1's rear included (best 2.0065; 2.2516 at -10 %,
2.1124 at +10 %), so check_recovery marks p1's rear a miss where 215 had it n/a. Out of
tolerance from the stages, which this pass does not refit: p2's latency (-10 ms), p3's mass
(-3.5 %).

Judged as written:
- P1 fails: p1's rear is constrained but at 2.294, not within 5 % of 1.1913.
- P2 fails on the cost (2.007, not under 1.98); p1's front is within 5 %.
- P3 holds: 0.9523 and 0.9933, the rear above 0.9839.
- P4 fails: p3's front is within 5 % (+4.4 %). Its cost fell from 2.16 to 0.362.
- P5 fails: p1 131 and p2 133 are under 136 and 135; p3's 132 is over 124.

So, by the rule above: issue 215's first limit stands, now worse, since the probe calls
the wrong rear constrained; and p3's front is reported recovered, p3 stays the held-out test
of v1, and v2 is still due. Nothing is changed.

p1's search never evaluated a point near the truth: the grid's rear values are 0.3, 0.524,
0.916 and 1.6; its best cell was (0.916, 1.6) at 16.3, from which Nelder-Mead climbed to a
rear of about 2.3. At the result `sideslip_peak` is out low in 4 of 4, as at 215's 2.439.

### W10: p1's frictions at the truth (241, 2026-11-30; prediction before the run)

*The question.* Did p1's friction pass miss a deeper minimum near the truth, or does its
cost, at the stage's other values, prefer a high rear?

*The run.* One twin evaluation, on the re-judge's tree and install: p1's
`fit_p1_stiffness.yaml` with the two frictions set to the truth (0.6796, 1.1913) and
everything else left at the stage's values, M6 and M6b only, one repetition, costed as the
pass costs it (`refine_twin.py --only M6,M6b --anchor 0 --grid 0 --max-evals 1 --probe 0`,
against the same real p1 logs).

*What each answer predicts.* The pass's best is C = 2.0065, and its resolution is
max(0.05 C, 0.005) = 0.100 (`is_constrained`). Let T be the cost at the truth (the run's
`eval 1`, its start point).
- (M) The search missed a deeper minimum: T under 1.906.
- (H) The cost prefers a high rear at the stage's other values: T over 2.107.
- Between 1.906 and 2.107: the two cannot be told apart at the search's resolution, and the
  result decides nothing.

*Expectation, not a rule.* (M) is more likely: p1's stage values are close to its truth
(mass -1.0 %, latency +4 ms, `speed_kp` -3.6 %), and the twin at p1's full truth passes all
four `sideslip_peak` bands (W11).

*What follows.* (M): the grid's spacing misses p1's valley, and a finer grid or a start at
the truth's region is proposed as a code change, with its own tests, predictions and gate.
(H): the friction pass makes up for the stage, as on p3 in 215, and the next step is the
stage's, not the search's. Neither changes code in this step.

*The result* (241, 2026-11-30, 15:10 CST; the same NAS folder, `truth_p1_point.log`): T =
0.145, against C = 2.0065: (M), by a factor of 14. The worst quantity at the truth is
M6b's `heading_change_braking` (side 1, 2.5 m/s; -0.84 in the pass's `worst` column). So
the cost at the stage's other values has its minimum near p1's truth, and the friction pass
does not reach it: from the grid's best cell (0.916, 1.6) Nelder-Mead goes up the rear,
away from 1.19. Issue 215's first limit is updated to say so (the probe now calls a wrong
rear constrained). A search change (a finer grid, or a second start) is the next proposal,
as its own code step with tests, predictions and a gate; nothing is changed here.

## Not in scope

- Shipping a RoboRacer control model: the user owns it.
- CARLA for the indoor field: Isaac only.
- Building the user's field: they author it; scensim loads it.

## Open questions

- Which open RoboRacer stack is the reference for step 5? Answered: f1tenth_system,
  `humble-devel` (133, 2026-11-20).
- The physics rate: does a 1/10 car need more than 100 Hz substeps, and what does that cost?
- Does a user component need ground truth? Answered (the user, 2026-11-20): the car's own
  sensors by default; ground truth only as declared, and only what the user also measured on
  the real car, delivered with its latency and noise (design note 2.4).
