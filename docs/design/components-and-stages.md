# Vehicle components and authored stages: the design

Formerly sections 1 to 4 of roboracer-indoor-twin.md (moved to NEWSLabNTU/2026-roboracer-twin,
private).

This note is the design of four scensim interfaces:

- the plug-in point for a user's control component (section 1);
- the component's interface, its substep contract, commands, sensors, naming and batched form
  (section 2);
- an authored USD stage as the source of truth for a map (section 3);
- the vehicle interface for an `ackermann_msgs` or VESC stack (section 4).

It was written as sections 1 to 4 of the RoboRacer indoor twin's design (roadmap 091 step 1,
approved by 133 on 2026-11-20). The twin, its measurement protocol and its procedure moved to
NEWSLabNTU/2026-roboracer-twin (private) on 2026-12-04 (#132); these generic parts stay here.
The section numbers are the original ones, which code in scensim and its components cites.

Read against `sim_vehicle_ecu` b4dda7d (`signals`, `calibration`, `powertrain.make`, `ecu`) and
aib b05142f (`rig`, `gen`, `isaac/vehicle.py`, `isaac/ego.py`, `runner`). Where the text names
a RoboRacer, a VESC or f1tenth_system, they are the example the interfaces were designed
against.

## 1. Where the component sits today

aib builds the ego from a rig: a `VehicleParams` for the PhysX vehicle and a
`sim_vehicle_ecu.Calibration` from the spec. The PhysX vehicle runs with "drive none": it has
no engine model of its own. On every physics step of the world, `Ego.before_substep(dt)` calls
`Vehicle.apply(cmd, dt, state)`, which does three things:

1. builds `Request(acceleration, velocity, tire_angle, gear)` from the vehicle interface's last
   command;
2. calls `Ecu.step(request, sensors, dt)`, where `sensors` are the car's own readings after
   the last step: four wheel speeds, the yaw rate and two accelerations, or `None` before the
   first step;
3. writes each wheel's drive torque, brake torque and steer angle into PhysX. The bicycle tire
   angle is split into Ackermann angles by `aib.control`, and `release_sticky` is applied
   (issue 070).

`Ecu` is steering, then the estimator, then ESC, then the powertrain. `powertrain.make` picks
`ideal` or `ev` by name, and `fmu` and `physx` raise `NotImplementedError`. A "substep" here is
one world physics step: `dt = 1 / (frame_rate x substeps)`, 1/60 s at the defaults. Inside it,
PhysX's vehicle runs its own `physx_substeps` with the torques held. `teleport` calls
`ecu.reset()`.

On a RoboRacer, the user's control component is the whole of `Ecu`, not only its powertrain:
- the VESC (speed control, motor, its own current and brake limits);
- the servo, which is the steering actuator.

So **the plug-in point is `Ecu`'s place**. Step 2 makes `Ecu` itself the first implementation
of the interface, with `ideal` and `ev` inside it, as the roadmap asks.

## 2. The control component

### 2.1 The interface

A component is a Python class. It must be pure, which means it uses no ROS, no simulator
import, no I/O in `step`, no threads, no wall clock, and no unseeded randomness. It may use the
standard library and `numpy`, which Isaac Sim's Python provides. It is imported by the world
server's interpreter: Isaac's Python 3.12, not the system's 3.10.

This is a real constraint on a user's model, and it is stated as such:
- **A compiled model** (C, C++, Simulink, Modelica, a vendor's binary) goes through the `fmu`
  component (2.5): exported as an FMI 2.0 co-simulation unit, it is stepped by a shipped
  component.
- **A model that needs ROS** (a node, a topic, a service) goes through neither. It cannot be
  stepped inside the physics loop, and a ROS node acting a step late is what 091 rules out.
  Such a model has to be reduced to its input-output behaviour first: the measurements of 5
  and a component fitted to them.

```python
class MyCar:
    commands = "ackermann"           # or "vesc", or "autoware": what it takes (2.3)

    def __init__(self, vehicle: dict, params: dict, seed: int):
        """vehicle: the spec's document as the simulator's body sees it (geometry, inertia,
        wheels, tires, steering; spec v2). params: the testbench's `params:` for it. seed:
        the run's seed, for any modelled noise."""

    def reset(self):
        """A new episode: a spawn, a teleport, a scenario start. Every state at rest."""

    def step(self, command, sensors, dt) -> Actuation:
        """One physics step of dt s. command: the last command received, or None before the
        first one (2.3). sensors: the car's own readings after the last step, or None on the
        first step after a reset (2.4)."""
```

`Actuation` is `sim_vehicle_ecu.signals.Actuation`, with one optional field added:

| field | unit | meaning |
|---|---|---|
| `drive` | N m, 4-tuple | drive torque per wheel, signed along the car's x; FL, FR, RL, RR |
| `brake` | N m, 4-tuple | brake torque per wheel, a magnitude (it opposes the wheel's spin) |
| `tire_angle` | rad, + left | the bicycle tire angle after the steering actuator; aib splits it by the spec's linkage (`steering.ackermann`) |
| `telemetry` | dict, optional | what the real controller reports (for a VESC: `erpm`, `duty`, `current_motor`, `current_input`, `voltage_input`, `tachometer`), in its own units, for the vehicle interface to publish (4.2) and the run to record |

The rules for `step`:

- **Units.** SI throughout: m, s, rad, N m, m/s. Wheel order FL, FR, RL, RR, as
  `sim_vehicle_ecu.signals`. A car with one motor and a differential returns the torque at
  each wheel after the differential. The component owns the driveline, so the gear ratio and
  the differential's split are its own business.
- **Ground truth only as measured.** By default `sensors` are the readings a real car has
  (2.4), as with `sim_vehicle_ecu`. A component may declare ground-truth inputs it needs, but
  only quantities the user also measured on the real car, for example by motion capture
  (2.4). This answers 091's third open question (the user, 2026-11-20): what the component sees
  is what the user can measure.
- **Determinism.** The same `(command, sensors, dt)` sequence after `reset()` gives the same
  outputs. Noise is drawn from a generator seeded by `seed`.
- **Cost.** At most 0.1 ms per call, mean, per car, measured on the world server. The budget
  assumes a physics rate of 600 Hz, the upper end expected for a 1/10 car (2.2): 600 x 0.1 ms
  is 6 % of one core per car. `sim_vehicle_ecu`'s `ev` is about 0.05 ms. The budget scales
  with the rate: at `physics_hz` f, it is 60 / f ms. Above it, the run goes ahead. `testbench
  check --deep` times 1000 calls on a canned input and warns with the measured mean and the
  budget, and each run's record carries the component's measured mean and maximum per call.
  A slow component is never refused: it costs wall time, not correctness, since the simulation
  is lockstep.
- **Failure.** If `step` raises or returns a non-finite or ill-shaped value, the run errors,
  with the component's name and traceback in the world server's log. There is no fallback to
  another component, because it would drive a different car.
- **Limits.** scensim clamps nothing. What the component returns is what PhysX gets, except
  `release_sticky` (issue 070), which still applies, because it is PhysX's quirk and not the
  car's.

### 2.2 The substep contract

- `step` is called once per world physics step, before PhysX steps, with that step's `dt`. The
  torques are held through PhysX's internal vehicle substeps.
- **The command** is the latest one the vehicle interface received, held (zero-order hold)
  from the first physics step after it arrived. A command arriving mid-frame takes effect at
  the next frame's first step: the bridge delivers commands once per frame, as today.
  `command.age` (s, since it was received, in simulation time) lets the component model its
  own timeout. A real VESC brakes after its configured timeout, and that is the user's to
  model, not scensim's.
- **The sensors** are those after the previous physics step, so the component acts on a
  one-step-old reading, as a real controller does on its last sample.
- **reset()** comes before the first step of each episode, after every teleport, and after a
  respawn of the car. The first `step` after it gets `sensors=None` and `command=None` (or
  the scenario's initial command).
- **The step rate.** The physics rate is the testbench's (`physics_hz`). A 1/10 car will need
  more than 60 Hz: its wheels' inertia is about 1e-4 kg m^2 against a full car's 1. The rate
  is fixed in step 3's measurements (091's second open question), not here. The component must
  work at any `dt` it is given, and a model that needs a fixed rate checks `dt` in `step` and
  raises.

### 2.3 Commands

The vehicle interface turns its topics into one of three command types. The component declares
the one it takes (`commands = ...`), and `testbench check` refuses a pilot whose vehicle
interface gives another.

| `commands` | fields (units) | from |
|---|---|---|
| `ackermann` | `speed` (m/s), `acceleration` (m/s^2), `jerk` (m/s^3), `steering_angle` (rad), `steering_angle_velocity` (rad/s), `age` (s) | `ackermann_msgs/AckermannDriveStamped` on `/drive` (4.1) |
| `vesc` | `motor` (one of `speed` ERPM, `duty`, `current` A, `brake` A, `position` rad, with its value), `servo` (0 to 1), `age` (s) | the VESC driver's command topics (4.1) |
| `autoware` | `sim_vehicle_ecu.signals.Request`: acceleration, velocity, tire_angle, gear | Autoware's control (today's aib) |

`ackermann` keeps the message's semantics:
- `speed` is the desired forward speed;
- a 0 `acceleration` or `steering_angle_velocity` means "as fast as possible";
- `steering_angle` is the virtual bicycle angle, + left.

`vesc` is the faithful level for a stack whose real car is a VESC. The user's own
`ackermann_to_vesc` (gains and offsets from their calibration) runs unchanged in their stack,
and the component sees exactly what the real VESC sees. That is 091's success criterion,
"the same commands it sends the real car".

### 2.4 Sensors

`sim_vehicle_ecu.signals.Sensors` as it is:
- `wheel_speeds` (rad/s, 4);
- `yaw_rate` (rad/s);
- `accel_x` and `accel_y` (m/s^2, body frame).

A RoboRacer's VESC measures the motor's speed, not the wheels'. The component derives it from
the driven wheels and its own gear ratio and differential, which it owns (2.1). The IMU the
stack sees is the vehicle interface's (4.2), not the component's input.

**Declared ground truth.** A model fitted against measurements may need a quantity no onboard
sensor gives, when the user measured it on the real car (a motion capture's pose, say). The
component declares those inputs by name, and gets them in `sensors.truth`, a mapping holding
the declared names only:

```python
class MyCar:
    commands = "vesc"
    truth = ("speed", "yaw")        # declared ground truth: names from TRUTH_INPUTS
```

| name | unit | meaning |
|---|---|---|
| `pose` | m, rad | x, y, yaw in the map frame |
| `yaw` | rad | heading in the map frame |
| `velocity` | m/s | the body's velocity, x and y in the body frame |
| `speed` | m/s | forward speed over the ground |
| `yaw_rate` | rad/s | the body's, true (the sensor's is in `sensors.yaw_rate`) |
| `wheel_slip` | 1, 4-tuple | each wheel's longitudinal slip, PhysX's |
| `sideslip` | rad | the body's sideslip angle |

The rules for declared inputs:
- **Latency and noise.** Each declared input is delivered with an optional latency and noise
  model, set per run (the testbench's `component: {truth: {speed: {latency_s: 0.02, noise_std:
  0.01}}}`): the value is the truth `latency_s` ago, plus Gaussian noise of `noise_std` from
  the run's seed. The default is none and none. The model should match how the real
  measurement was taken.
- **Provenance.** The run records the declared inputs with their latency and noise in
  `provenance.pilots.<entity>.component`.
- **Session inputs.** Besides ground truth, a component may declare `battery_voltage` (V), a
  session condition the run records rather than a measurement of the world (6). It is
  delivered the same way, from the run's session conditions.
- **The check.** `testbench check` refuses a component that reads an undeclared input (it gets
  only what it declared, and a name outside `TRUTH_INPUTS` is refused when it loads). It also
  refuses a latency or noise setting for an input the component did not declare.

### 2.5 How it is named

The component's name goes in the **spec**, so the car is the same wherever it is loaded:

```yaml
# vehicles/my_racer.yaml (spec v2)
powertrain:
  model: component
  component: my_racer_model:vesc_servo      # an entry point in group scensim.vehicle_components
  params: {erpm_gain: 4614.0, servo_gain: -1.2135, servo_offset: 0.5304}
```

A testbench may replace it or its params for one pilot. This is for fitting: the same car with
two candidate models.

```yaml
pilots:
  ego:
    kind: launch
    vehicle: my_racer
    component: {entry_point: my_racer_model:vesc_servo_v2, params: {...}}
    overlays: ["{workspace:racer}/install/setup.bash"]
```

**Found by entry point.** The name is a Python entry point in group
`scensim.vehicle_components`, declared by the user's package, the way colcon declares its
plugins. The world server looks it up in its own interpreter, with the testbench's overlay
workspaces' Python paths added (the `{workspace:<name>}` mechanism the pilots' `overlays`
already use). This is why it must be pure Python: a colcon workspace built for the system's
3.10 installs a pure package that Isaac's 3.12 imports.
- `testbench check` imports it in Isaac's Python and refuses the testbench, naming the fix, if
  it is not found, not importable, or takes another command type.
- The run records the entry point, its package's version, and the sha256 of the module's file.
- scensim's repositories never hold a user's model.

`sim_vehicle_ecu` registers its own models under the same group: `sim_vehicle_ecu:ideal`,
`:ev`, and later `:fmu`. In the spec, `model: ideal` and `model: ev` stay as they are, as
shorthands for those entry points.

**The FMU.** `fmu` stays reserved in `powertrain.MODELS`. It becomes one shipped component,
`sim_vehicle_ecu:fmu`, whose `params` name the `.fmu` file (relative to the spec). It wraps an
FMI 2.0 co-simulation unit and maps its variables to `command`, `sensors` and `Actuation` by a
table in `params`. So an FMU is not a second plug-in mechanism: it is a component like any
other. It needs an FMI runtime in Isaac's Python (fmpy). That is a dependency to settle when it
is built, not in 091.

### 2.6 The batched form

A batched executor, such as an Isaac Lab environment (roadmap 092 K2), steps N cars of one
component at once. The batched form is the same component over N slots, on arrays. It is
`sim_vehicle_ecu.batch`, and numpy is imported there only:

```python
class MyCarBatch:
    commands = "vesc"                 # as the scalar form (2.3); so are truth and driven
    def __init__(self, vehicle: dict, params: dict, seeds: list): ...   # seeds[i]: slot i's
    def reset_batch(self, mask): ...  # mask [N] bool: the slots to reset
    def step_batch(self, commands, sensors, dt) -> dict: ...

class MyCar(sim_vehicle_ecu.batch.ScalarOf):
    batch = MyCarBatch                # the scalar form is the batch at N = 1: one code
```

The arrays are the scalar types' fields, struct of arrays, with the slot first:

| | keys and shapes |
|---|---|
| commands, `autoware` | `acceleration`, `velocity`, `tire_angle`, `gear` [N]; `valid` [N]: False where the scalar form gets None (before the first command) |
| commands, `ackermann` | `speed`, `acceleration`, `jerk`, `steering_angle`, `steering_angle_velocity`, `age` [N] |
| commands, `vesc` | `motor` [N], an index into `MOTOR_MODES` (-1 for no command); `value` [N]; `servo` [N], NaN for no command; `age` [N] |
| sensors | `wheel_speeds` [N, 4]; `yaw_rate`, `accel_x`, `accel_y` [N]; `valid` [N]: False where the scalar form gets None (the first step after a reset); `truth`: {declared name: [N] or [N, k]}; `truth_valid`: {declared name: [N]}, False where a slot's reading lacks that name (not available yet) |
| actuation | `drive`, `brake` [N, 4]; `tire_angle` [N]; `telemetry` {key: [N]}, optional |

The rules:

- **One step, every slot.** `dt` is one value, the world's step. `reset_batch(mask)` resets the
  slots marked; the first step after it has `valid` False in those slots.
- **Per-slot seeds.** Slot i's seed is the one a single component for that car would get. A
  batched form that draws noise keeps one generator per slot and draws in the same order, so
  slot i draws what the single car draws. `random.Random` per slot does this; one numpy
  generator over all slots does not.
- **Truth.** Declared truth is per slot, as in 2.4, and the same check applies. Every declared
  input has its array whether or not a slot has it. Where `valid` or `truth_valid[name]` is
  False, its zeros are not a reading, and the scalar form's truth dict lacks the name.
- **The shape contract for later backends.** Torch and Warp keep these keys and shapes. A batch
  declares `array_api` and `dtype` (float64): "numpy", or a tuple of the namespaces it is
  written over (`sim_vehicle_ecu.xp`: numpy and torch, 092 K2.2c). `load_batch(...,
  array_api="torch", device="cuda")` builds it on torch on that device, its commands, sensors
  and actuation tensors there, nothing in its per-step path brought to the host.
  `roboracer_vesc` is the first: one code, numpy and torch on CPU and GPU equal bit for bit
  (its `test_torch.py`), its pending commands drained in one pass, a queue overflow a device
  flag on torch (`check`, at each reset) and an error at once on numpy, and only a car with
  latency jitter drawing on the host.
- **Bit for bit.** A batched form equals N scalar steps exactly only when both compute
  elementwise with `+ - * /`, sqrt, min, max, clip, where and comparisons. Two things differ in
  the last bit:
  - numpy's `exp`, `log`, `tanh` and `arctan2`, which may use numpy's own vector kernels, not
    Python's `math`;
  - reductions. `np.sum` and `np.mean` add pairwise, ((a + b) + (c + d)); a scalar loop adds
    ((a + b) + c) + d. Python 3.12's built-in `sum()` of floats is compensated (Neumaier), and
    differs from both: on 20,000 random sums of four wheels it differed from the loop in 6,562.
    3.10's does not.

  So a reduction (a sum, a mean or a dot over the wheels) is written out in one order in both
  forms, never `np.sum` or `sum()`. A batched form that needs a transcendental says so, or
  computes it per slot with `math`.
- **No batched form.** `load_batch(name, ...)` gives the component's `batch` class when it
  declares one. Otherwise it gives `LoopBatch`: N instances, each stepped by `step`. That is
  correct but slow (one Python step per slot) and flagged `vectorised = False`, with
  `loop_of = <name>`, so an executor that needs throughput calls `require_vectorised`, which
  refuses it by name. `fmu` runs as `LoopBatch`. An FMU is N instances of one unit, and a unit
  with `canBeInstantiatedOnlyOncePerProcess` is refused, as for two cars. `ev` and `ideal` have
  batched forms: `EvBatch`, the onboard computers' chain over arrays, and `IdealBatch`, the
  same chain with the `ideal` powertrain (#270). Each equals its scalar car bit for bit, within
  the tire angle's trig when the car steers. At N = 1024 IdealBatch takes about 0.5 ms a step
  on numpy, against about 21 ms as a LoopBatch.
- **Checks.** `checked_batch` refuses an actuation of the wrong shape, a non-finite value or a
  negative brake, naming the field and the slot.

The timing, on newslab-server139, is for a VESC-like test car in array form (sim_vehicle_ecu's
`test/batch_cars.py`) against the same car looped, and the shipped `ev` looped
(`test/bench_batch.py`). Mean ms per step, system Python (Python 3.10, numpy 1.21) and Isaac's
(3.12, 2.3):

| N | batched | batched, a Python Random per slot | the same car, LoopBatch | `ev`, LoopBatch |
|---|---|---|---|---|
| 1 | 0.018, 0.012 | 0.016, 0.012 | 0.009, 0.006 | 0.037, 0.027 |
| 256 | 0.017, 0.014 | 0.068, 0.051 | 1.35, 1.10 | 7.6, 5.3 |
| 2048 | 0.030, 0.023 | 0.40, 0.32 | 12.4, 10.4 | 69, 55 |

At one slot the batched form costs about twice the scalar form, because of the array overhead.
At 256 slots it is about 80 times faster than the loop, and at 2048 about 400 times. With a
per-slot Python generator the factors are about 20 and 30: the generator costs about 0.15 us
per slot-step.

The vectorised reference was the roboracer project's stand-in VESC component (091 W23), an
example in that project and not a shipped model: a car's control component stays the user's
(091), and one model is kept, not two. The project moved to NEWSLabNTU/2026-roboracer-twin
(private) with the VESC. scensim's own test component (`src/scensim_batch/test/data/`, #132)
now exercises this form in the batch's device-residency test.

## 3. The USD stage as the source of truth

### 3.1 The stage and its map directory

An indoor field is a map directory whose `isaac/world.yaml` names the user's stage:

```yaml
usd: ../field.usd           # relative to world.yaml, or absolute
authored: true              # the stage's authored attributes win (3.3); default false
map_origin: [0.0, 0.0, 0.0]
```

The stage must:
- be in metres and Z up (`metersPerUnit` 1, `upAxis` Z), as Isaac Sim's own default;
- hold the field only: floor, walls, cones, furniture.

The car comes from the spec and rig as today. A prim with `PhysxVehicleAPI` in the stage is
refused by name, since two cars would collide on spawn. A stage in other units or Y up is
refused with the fix (reference it from a Z-up metre stage), not converted silently.

A scanned field is layered. The root stage sublayers a visual layer (Isaac's NuRec Gaussian
splats, or a mesh made from the scan) and a physics layer of colliders authored in Isaac's editor
(floor, walls, cones). The physics layer is required, since splats and a scan mesh have no
collision; the map check refuses an authored stage with no collider. The raw scan is evidence,
not part of the stage: `world.yaml` lists it, with any other measurement files, relative to the
map directory, and the run's record hashes each one (3.4):

```yaml
evidence: [scan/field.e57, scan/tilt_tests.csv]
```

A measured attribute names its source on its prim: `scensim:source`, a note (`"tilt test,
2026-11-21, 12 trials"`) or an asset path to the measurement's file, which the record hashes.
The record lists every physics material's frictions and restitution and every body's mass with
its source; an authored floor friction with no source is a note in the map check, not a
refusal.

SSv2 needs a lanelet2 map even when every entity is placed by `WorldPosition`. The map
directory holds a minimal one: one lane loop along the track, which
`python -m scensim_isaac_world.loop` generates from a centreline the user draws (a CSV of x, y
in the map frame, or a `BasisCurves` prim of the stage), with the lane's width and driving
direction as arguments. Its latitudes and longitudes are synthetic, a TransverseMercator at the
origin 0, 0 as on the CARLA towns, and the map's header says so. It also writes a flat point
cloud of the lane (`pointcloud_map.pcd`), since SSv2's map loader refuses a map directory with
none; it is not a localisation map. A RoboRacer stack's own occupancy map
(`map.pgm` and `.yaml`) is the user's and is not scensim's concern.

### 3.2 What scensim reads, and what it may set

| attribute (authored) | read by | use |
|---|---|---|
| colliders (`UsdPhysics.CollisionAPI`) and their geometry | PhysX directly | the car's wheels and body hit them; objects collide as authored |
| rigid bodies (`RigidBodyAPI`, `MassAPI`), joints | PhysX directly | movable objects, such as a cone that can be knocked over, behave as authored |
| a collider's physics material (`UsdShade` binding, purpose `physics`; `PhysicsMaterialAPI` `dynamicFriction`) | the surface layer | the wheel's friction on that ground (3.3) |
| `scensim:surface` (token, on a collider or an ancestor) | the surface layer | a class of the class table (`surface_classes.yaml`) for that ground: its tyre curve, wetness and soil as well as its friction |
| `semantics:labels:*` | the surface layer, sensors | ground labels as on the towns; the camera's segmentation |
| `PhysicsScene` gravity | PhysX | as authored |
| lights, materials, textures | the renderer | as authored |

scensim never writes into the user's layers. The world server's stage has its own root layer,
in memory, and the user's stage is referenced into it (under `/World/env`), so every write of
scensim's lands in a layer the server owns. A load is refused, naming the layer, if any of the
user's layers ever holds an unsaved edit. The stage is never saved by scensim.

| set by scensim | why |
|---|---|
| the physics step (`PhysicsScene` `timeStepsPerSecond`) and solver settings | scensim owns time (`physics_hz`); the authored value is recorded beside the one used |
| the egos, NPCs and their sensors, under `/World/entities` | the scenario's entities |
| per-wheel tire friction tables (`/World/vehicleTireFriction`) | how the friction of 3.3 reaches PhysX's vehicle, which uses no ground materials (aib) |
| the surface layer's soil plates, rut tiles and road tiles, where a Track C record asks for them | as on the outdoor maps |

An authored attribute that scensim overrides for a run is listed in the run's record (3.4),
with both values. This applies only to the physics step and to the overrides of 3.3.

### 3.3 Precedence for the ground under a wheel

PhysX's vehicle takes a wheel's friction from its own tire table, not from the ground's
material. So on an authored stage, scensim reads the material and writes it into the table.
This is what makes "set the floor's friction in the editor" work. Highest first:

1. **a Track C record given for this map** (`surfaces.yaml` zones, `road_detail.yaml`), where
   it covers the point. These are optional overrides, and a run records which applied;
2. **the authored `scensim:surface` class** on the collider or an ancestor;
3. **the authored physics material's `dynamicFriction`**, taken as the peak friction of our
   tires on that ground, on the same scale as the class table's `mu`. That is the quantity the
   user measures (the twin's measurement M6, in its design's section 5,
   now in NEWSLabNTU/2026-roboracer-twin (private)). Internally it is divided by the reference class's `mu` (1.12, the
   issue 013 reference: the Model 3's tire on asphalt) before it scales the car's tire table,
   exactly as a class's `mu` is, so a floor authored at 1.12 drives as asphalt does. This is
   not PhysX's own meaning. For PhysX it is the coefficient between two colliders, and the
   vehicle's tires ignore it. So step 6's guide says so where the user sets it in Isaac's
   editor (the material's Physics properties), with M6's value to enter;
4. **the reference class** (`surfaces.NO_MAP`) when nothing is authored.

Two more rules apply:
- the scenario's `RoadCondition` `frictionScaleFactor` multiplies the result everywhere and is
  recorded;
- the scenario's label classes (`scensim.default.<Label>`) apply only at step 4's level, to
  grounds with nothing authored. On an authored stage, a scenario that sets one for a label
  whose grounds carry an authored material is refused by `testbench check`. The scenario stays
  about the scenario.

Objects (walls, cones, furniture) are PhysX's alone: their mass, friction and restitution as
authored, with no layer of scensim's in between. For every contact that is not a tire on the
ground (the car's body against a wall, a cone on the floor, a prop against a prop), PhysX uses
the materials' values as authored, unscaled; the conversion above touches only the tires.

### 3.4 The run's USD hash

Each run's `result.json` gets `provenance.stage`:

```json
{"root": "field.usd",
 "sha256": "<sha256 over the sorted list of layer identifiers and file hashes>",
 "layers": {"field.usd": "<sha256>", "props/cone.usd": "<sha256>", "...": "..."},
 "assets": {"textures/floor.png": "<sha256>"},
 "overrides": {"/World/PhysicsScene.timeStepsPerSecond": {"authored": 60, "used": 600}},
 "records": {"surfaces.yaml": "<sha256> | null", "road_detail.yaml": "<sha256> | null"}}
```

- **What is hashed.** Every layer the stage composed (its layer stack, references and payloads,
  `UsdUtils.ComputeAllDependencies`) and every asset it resolved, by file content, not by
  modification time.
- **Unresolved dependencies.** An unresolved one refuses the run, naming it.
- **One hash per load.** The hash is computed once per `LoadWorld` and shared by the runs on it.
- **A changed field.** A stage edited in Isaac's editor and saved gives a new `sha256`, and the
  run's `why` and `compare` name the changed layer. This is 091 step 4's exit check.

## 4. The vehicle interface for an `ackermann_msgs` stack

The pilot's vehicle side gets a profile, `vehicle_interface: ackermann | vesc | autoware`
(default `autoware`). It sets the topics, and the command type of 2.3 that it hands the
component. Topic names follow f1tenth_system's `humble-devel` (the twin's reference stack) and are
remappable per pilot (`remap:`), since stacks differ (f1tenth_gym_ros uses `/ego_racecar/odom`).

### 4.1 In

| profile | topic | type |
|---|---|---|
| `ackermann` | `/drive` | `ackermann_msgs/AckermannDriveStamped` |
| `vesc` | `/commands/motor/speed`, `/duty_cycle`, `/current`, `/brake`, `/position` | `std_msgs/Float64` (the VESC driver's) |
| `vesc` | `/commands/servo/position` | `std_msgs/Float64` |

The last message on any of the motor topics wins, as on the VESC driver.

### 4.2 Out

| topic | type | from | `ackermann` | `vesc` |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | the spec's lidar with `message: laser_scan`: one ring of a full turn, the scan's window kept, urg_node's layout and QoS (reliable, depth 20); one whole revolution per frame | yes | yes |
| `/sensors/imu/raw` | `sensor_msgs/Imu` | the spec's IMU: in SI with its frame for `ackermann`; for `vesc` as the driver gives it, in the VESC's units (g, deg/s) with no frame_id | yes | yes |
| `/odom`, tf `odom` to `base_link` | `nav_msgs/Odometry` | wheel speeds and the tire angle, by the same kinematics as `vesc_to_odom` | yes | no: the user's `vesc_to_odom` makes it from `/sensors/core` |
| `/sensors/core` | `vesc_msgs/VescStateStamped` | the component's `telemetry`, sampled after every physics step and published at `core_rate_hz` (default the driver's 50 Hz), each stamped at its tick | no | yes |
| `/sensors/servo_position_command` | `std_msgs/Float64` | the command echoed, as the driver does | no | yes |
| `/sensors/imu` | `vesc_msgs/VescImuStamped` | the spec's IMU, in the driver's own message | no | yes |
| `/clock` | | the bridge | yes | yes |
| ground truth (`/scensim/<entity>/ground_truth`) | `nav_msgs/Odometry` | the world | for scoring only; the stack must not need it | |

`vesc_msgs` is a build dependency of the vehicle side only for the `vesc` profile. It comes
from the user's workspace, which a VESC stack already has, so scensim does not vendor it.

