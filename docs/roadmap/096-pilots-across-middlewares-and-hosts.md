# Phase 096: Pilots Across Middlewares and Hosts

Let a testbench hold an ego whose Autoware runs on another RMW (rmw_zenoh_cpp), on a fixed ROS
domain, with its own play_launch settings, started outside the stack, and split across two
machines: acb_bridge and the vehicle agent beside CARLA, Autoware on an AGX Orin over zenoh.

**Status:** tracked in [#69](https://github.com/NEWSLabNTU/scensim/issues/69). At the cutover (2026-12-03): approved 2026-12-02 (the user, through 133), in the order E, A, B, C, D, with the
decisions below. E is 241's; 133 assigns A to D once E is in. It answers issues 248, 249 and 250 (NXP 175, on its branch
`fix/247-ego-av-spec-physics`, 222a4b50) and the ego detection rtss laptop's two-host run hit
(item E).

**Why**: the RTSS safety-island demo (2026-rtss-work-demo) runs exactly this system: Autoware
1.5.0 on rmw_zenoh_cpp, domain 10, beside an NXP island board and takeover nodes on the same
zenoh graph. scensim cannot hold it as a testbench today, so the demo stays on the developer
recipes (`just run ego_launch:=none`, `just ego-av`, `just scenario-direct`) and gets no runs,
results or claims. The same holds for any team whose Autoware deployment is not Cyclone on a
seat's domain on the CARLA host.

## Sources

- Issues 248, 249, 250 (NXP 175, 222a4b50), read in full.
- NXP 175, 2026-12-02: the demo's traps (its `demo/carla/README.md`, "Traps found bringing it
  up", 2026-10-14), the domain, the play_launch config, what a run must record.
- rtss orin and rtss laptop, 2026-12-02: the live split on the demo's branch `carla/two-host`
  (180572b, on scensim v0.2.1 72939722). No act had completed on it when this was written:
  attempts 1 and 2 stopped at start (issue 253, item E); attempt 3, with the acb half under
  play_launch on 8082, was running.
- scensim main 65c15380: `autoware_env.bash`, `overlay_env.bash`, `launcher.py`, `stack.py`
  (`plan`, `assign_domains`, `ready_command`, `pilot_argv`, `ros_env`), `project.py` (G34,
  `COMMON_PILOT_KEYS`, `KIND_KEYS`), `seat.py`, `scripts/stack_up.bash`,
  `pilots/autoware.launch.xml`, `scensim_launch/scripts/ego_ready`,
  docs/design/projects-and-pilots.md (Host settings, Seats, Pilots).

## The demo, as it runs today

| Host | Processes | Middleware |
|---|---|---|
| CARLA host (x86, laptop) | CARLA 0.9.16; the stack (bridge, relay; SSv2 per run), and the world server in the ego domain (issue 252) | Cyclone, localhost profile, domain 9 (the world server 10) |
| | acb_bridge and the vehicle agent, under play_launch on web 127.0.0.1:8082 (`acb-laptop.launch.xml`) | rmw_zenoh_cpp, domain 10, a peer of a local rmw_zenohd (tcp/localhost:7447) |
| | rmw_zenohd, linked router to router with the Orin's (tcp/192.168.71.2:7447) | zenoh |
| AGX Orin (aarch64) | Autoware 1.5.0 (`autoware_sim_profile`, scensim's Autoware overlay (rtss orin's word; the laptop cannot see it), the demo's overlay with a patched librclcpp), play_launch `--container-mode observable -c demo/carla/play_launch.yaml`, a systemd user unit, not restarted on exit | rmw_zenoh_cpp, domain 10 |
| | rmw_zenohd on tcp/[::]:7447; the island gateway (a second rmw_zenohd, serial at 921 600 baud, linked to 7447); takeover nodes | zenoh, domain 10 |

What crosses the link is zenoh between the two routers: /clock from acb_bridge (about 89 Hz,
fine), the sensors (the 128-channel lidar alone is about 42 MB/s, estimated from its 2.62 M
points/s of 16 B; iperf3 and topic rates are still to be measured), the vehicle interface and
ADAPI. The relay's TCP port (5560) and the world server's release sockets (5556, 5557) stay on
the CARLA host: the agent and acb_bridge are beside them. Everything runs on simulation time;
the Orin follows the laptop by chrony (offset -44 µs, error bound ±6 ms). The map is a local
copy on each host.

The traps that shape this phase (NXP 175):

- **Trap 3, zenoh join churn.** In play_launch's isolated container mode (about 200 processes,
  each a zenoh peer) a composable can hang in its constructor for good. Without
  `ZENOH_RUNTIME="(net: (worker_threads: 8))"` the first start hung iv_msgs' composable for 7
  minutes ("composable 124/125 loaded (1 pending)"); with it, rarer but not gone (one start wedged
  /adapi/node/mrm_request; one of five left behavior_path_planner waiting for scenario_topic).
  Observable mode (one process per container, about 80) and a paced, self-healing start
  (play_launch's `startup.max_concurrent: 16`, `composable_node_loading.stall_*: restart`)
  started 6 of 6.
- **Trap 5, the 62 MB latched /map/pointcloud_map missed.** topic_state_monitor never received
  it in 3 of 8 isolated starts (0 of 6 observable), holding /autoware/map in ERROR. The demo works
  around it in its diagnostic graph; the cause (a start race, or a large message dropped under
  rmw_zenoh) is not established.
- Trap 1 (the island's always-on outputs, or a stand-in) and trap 2 (the patched librclcpp for
  rclcpp#2445, first on LD_LIBRARY_PATH for the ego only) are the demo's own; trap 2 already fits
  an autoware pilot's `overlays:` (G60).

## Rules

- **The scenario side stays Cyclone.** SSv2, the bridge, the relay and the world servers run on
  the stack's Cyclone profile in the scenario domain. Only a pilot's own processes change RMW.
  The two sides meet over the relay's TCP port, as now, so nothing in SSv2 or the bridge changes.
- **Project settings are arguments, host settings are environment** (CLAUDE.md). What the
  system under test is (its RMW, its fixed domain, its container mode and play_launch config,
  which parts the stack starts) is a project setting in testbench.yaml. How this host reaches it
  (a zenoh router's endpoint, `ZENOH_RUNTIME`) is a host setting.
- **No shims.** No generic environment or flag pass-through; the developer recipes' variables
  (`EGO_RMW_IMPLEMENTATION`, `EGO_ROS_DOMAIN_ID`, `container_mode:=`, `play_launch_args:=`) are
  not read by testbenches and are not aliased.
- **Never a second ego unannounced.** No path starts an ego while one is up; it refuses, naming
  what it found (item E).
- **A run records what ran.** Every new setting reaches `stack.json` and the run's provenance,
  and a part the stack did not start says so.

## Items

### A: a pilot's RMW and domain (issue 248)

**What changes.** `autoware_env.bash` and `overlay_env.bash` keep the stack's
`RMW_IMPLEMENTATION`, `CYCLONEDDS_URI` and `ROS_DOMAIN_ID` over a pilot's workspaces (on
purpose: 2026-11-15, a pilot on another profile was never discovered). A pilot gets its own
instead, applied last, for that pilot only, and every check that talks to it (ego_ready,
`registered`'s agent side, `scensim seat env <entity>`) uses the same.

**Approaches.**

1. *Pilot keys plus host settings (pick).* testbench.yaml: `rmw: zenoh | cyclone` (default
   cyclone) and `domain: <n>` (default: the seat's next pilot domain). Host settings: `zenoh:
   {router: tcp/localhost:7447, runtime: "(net: (worker_threads: 8))"}`, giving
   `ZENOH_CONFIG_OVERRIDE` (connect to the router) and `ZENOH_RUNTIME` to every zenoh pilot. The
   stack exports the pilot's set after the pilot's workspaces in both env scripts (the env
   scripts take it as arguments, not from the inherited environment, so an overlay cannot undo
   it). stack.json's pilot entry and provenance gain `rmw`, `domain`, `zenoh.router`.
   *For*: the system under test is declared in the testbench and travels with it; a host
   only says where its router is. *Against*: two new settings tables to check.
2. *Host settings only*, as the developer recipes' `EGO_RMW_IMPLEMENTATION` and
   `EGO_ROS_DOMAIN_ID`. *For*: smallest. *Against*: the same testbench runs a different system
   on another host, and a claim cannot tell (UC4); against the settings rule.
3. *A pilot `env:` map.* *For*: covers any RMW's variables. *Against*: a shim by another name;
   no check can know what it changed; readiness cannot follow it.

**Domain.** A fixed `domain:` is a project setting because the demo's island firmware bakes 10
in (`CONFIG_NROS_DOMAIN_ID=10`). Two RMWs do not share a graph, so a fixed zenoh domain cannot
collide with a Cyclone seat's domains; it can collide with another stack on the same router.
The stack therefore takes a lock `<seat_locks>/zenoh-<router>-<domain>.lock` (flock, as the
seat's), and refuses a second stack on that router and domain, naming the holder. A fixed
Cyclone domain must lie outside every seat's range in the host table and be at most 57.

**Stays refused.** Another RMW for the scenario side; `rmw: zenoh` on Isaac, whose rig publishes
the ego's car on the stack's Cyclone profile (issue 252); an RMW name other than the two listed
(`testbench check` also refuses `zenoh` when `rmw_zenoh_cpp` is not in the ament index); a
zenoh pilot without the host's `zenoh.router`; `CYCLONEDDS_URI` or `RMW_IMPLEMENTATION` in a
pilot's `args`; one pilot with parts on different RMWs (its vehicle side, agent and driver share
one graph: the agent reads the ADAPI).

**Tested without the demo's hardware.** Unit tests: the env scripts with a fake setup.bash that
sets `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` give the pilot's zenoh set; `plan()` writes the
pilot's RMW and domain into stack.json; the refusals by name; the router lock. A lane on one x86
host with `ros-humble-rmw-zenoh-cpp`: a local rmw_zenohd, a `simple` pilot on zenoh in domain
10, a scenario that drives it, `scensim seat env ego` on zenoh. Skipped, naming why, when
rmw_zenoh_cpp is not installed (as the Isaac lane is). The Autoware-on-zenoh version of that run
on 241 is the item's acceptance.

### B: container mode and play_launch config (issue 249)

**What changes.** `pilot_argv` passes `--container-mode isolated --composable-respawn on-crash`
to every pilot but carla_basic. A pilot may choose observable mode and give play_launch a
runtime config.

**Approaches.**

1. *Two named pilot keys (pick).* `container_mode: isolated | observable` (default isolated)
   and `play_launch_config: <path>` (relative to the testbench). `--composable-respawn on-crash`
   goes with isolated only (play_launch 0.42 warns that it has no effect in observable mode, as
   rtss orin saw). The config is read by `testbench check` and refused when it sets what scensim
   owns (the web address, the log directory, diagnostics); its sha256 goes into stack.json and
   provenance. ego_ready's `--reload-failed` runs only in isolated mode, and the record says that
   in observable mode a crashed composable ends its container.
   *For*: exactly the demo's set (trap 3); each value checked and recorded. *Against*: the next
   flag someone needs is another key.
2. *A `play_launch_args:` list* as `just ego-av` takes. *For*: any flag. *Against*: unchecked;
   it can contradict scensim's own flags; meaningless under `launcher: ros2`.
3. *A host setting.* *Against*: container mode changes how the system fails (a composable or
   its container), so it is the system's, not the host's.

**Stays refused.** Both keys with `launcher: ros2`; a config file outside the testbench; any
other play_launch flag; `container_mode` on carla_basic (it has no containers).

**Tested without the demo's hardware.** Unit tests of `pilot_argv` (each mode's flags, the
config's path) and of `testbench check` (a config setting the web address is refused, the
ros2 launcher refused). A lane: a `launch` pilot of a two-component container under observable
mode; play_launch's ledger shows one container process, and stack.json the config's sha256.

### C: a pilot the stack does not start, in part or whole (issues 250, and the split)

**What changes.** G34 refuses SSv2's `Autoware` controller on a `kind: none` pilot because the
stack starts no vehicle side for it. The demo needs two shapes: today's split (the stack could
start acb_bridge and the agent; Autoware runs on the Orin) and a fully outside ego (`just ego-av`
on any host, or the demo's own start), both with SSv2's managed Autoware ego (its `maxSpeed`,
engage and route).

**Approaches.**

1. *`external:` on an autoware pilot (pick).* `external: [driver]` or `external: [vehicle_side,
   driver]` names the parts the stack does not start. The pilot stays `kind: autoware`, so
   everything that describes the system (profile, `autoware_launch`, overlays, RMW, container
   mode) is still declared and recorded, and G34 holds. Readiness: the agent's `registered`
   (whoever starts it) and `ego_ready` on the pilot's RMW and domain (A), which rtss laptop's
   `_require-ego-stack` already passes across the link. For an external vehicle side, `scensim
   seat show` prints the relay port and the release endpoints it must use.
   *For*: one kind keeps one meaning; the split is `external: [driver]`, needing nothing new on
   the Orin. *Against*: an autoware pilot's keys that only matter to a started driver
   (`autoware_launch`, `container_mode`) are recorded but not enforced when it is external.
2. *`kind: none` with `vehicle_side: external`* (issue 250's suggestion). *For*: small.
   *Against*: `none` today means "the user's, no checks"; the run could not say what Autoware
   ran, and the split (stack-started vehicle side, outside driver) has no place in it.
3. *A remote start* (the stack starts Autoware on the Orin over ssh). *For*: the stack owns the
   whole ego, episode changes included. *Against*: credentials and host management in scensim;
   the demo does not need it (NXP 175: "external, scensim waits for registration is enough").
   Left for later.

**Provenance of an outside part.** The stack cannot see the Orin. A pilot with `external:` must
give `describe: [argv]`, a command run before each run whose JSON output is recorded in the
run's provenance (host, Autoware version, overlay commit, RMW, the island's firmware and whether
a stand-in replaced it, clock sync). Without it the run records `external: undescribed`, and a
claim refuses such runs (UC4 cannot compare them). Alternatives: a static block in testbench.yaml
(goes stale silently), or a provenance topic the outside part publishes (needs scensim code on
the Orin; later).

**Episode change.** A world load ends the stack's pilots, which it respawns. An outside driver is
its owner's to restart (the demo restarts it by hand between scenarios). The run waits for
readiness as for any pilot, up to its ready timeout, then errors naming the external part; it
never starts one itself.

**Stays refused.** `external:` on any kind but autoware (a `launch` or `command` pilot of your
own is already yours); an external driver without `ready` passing on the pilot's RMW; a run on
an undescribed external pilot inside a claim.

**Tested without the demo's hardware.** On one x86 host: the "Orin" is a second process group
with its own environment, a second rmw_zenohd on another local port linked router to router,
and a `simple` driver started by the test, not the stack. Tests: G34 passes for `external:`;
readiness waits for `registered` and `ego_ready`, and a run errors naming the part when the
outside driver is stopped; `describe` output reaches provenance; a claim refuses `external:
undescribed`. Then once with Autoware 1.5.0 on 241 as the outside driver.

### D: the split across hosts

**What changes.** With A, B and C, the demo's split is a testbench:

```yaml
pilots:
  ego:
    kind: autoware
    rmw: zenoh
    domain: 10
    external: [driver]
    container_mode: observable                 # recorded; the Orin's own start applies it
    play_launch_config: config/play_launch.yaml
    describe: [ssh, orin, /opt/demo/describe-ego]
```

with the host setting `zenoh: {router: tcp/localhost:7447}` on the CARLA host, whose router links
to the Orin's. The stack starts acb_bridge and the agent on zenoh in domain 10 (no play_launch
on 8082 needed), waits for the Orin's Autoware by `ego_ready` across the routers, and runs
scenarios with `scensim run`.

**Approaches.** Besides this (pick): a second scensim stack on the Orin, a "pilot host", run by
the first (*for*: the Orin's start recorded and restarted by scensim; *against*: a two-host
stack protocol, the seat lock and logs across hosts, aarch64 builds of scensim; a phase of its
own), or the CARLA client on the Orin (*against*: CARLA has no aarch64 client build).

**What is measured before calling it done.** The link's load and latency at the demo's sensor
set (the lidar alone is about 42 MB/s on 1 GbE), the lag of /clock and of the control command
across it (from the gap trace's command block and the bridge's wall stamps), and whether trap 5
appears under the split.

**Tested without the demo's hardware.** C's two-router test is this item's too; the aarch64
half is the demo hosts' (rtss orin, rtss laptop) to run once A to C land, with predictions
written first.

**Plan.** docs/superpowers/plans/2026-12-03-roadmap096-d.md: the testbench, the hosts as they
stand, measurements M1 to M5 with predictions fixed before any run, runs D0 to D3, and what
counts as done (2026-12-03).

### E: detect an ego by its agent, never start a second one unannounced

**What happened** (rtss laptop, 2026-12-02, scensim v0.2.1). `carla_up.sh` asks
`stack_up.bash`'s `stack_on_port` whether a separate ego is up, and that looks only for a
`play_launch launch ... --web-addr <ip>:<SCENSIM_WEB_PORT + 2>` process. The laptop's acb half
ran under `ros2 launch`, so `stack_up` printed "the stack (pid N) has no ego and the scenario
needs one: restarting it", stopped the `ego_launch:=none` stack, and started `just run` with its
own ego: about 200 processes on Cyclone in domain 10, cut off from the zenoh graph. SSv2 then
failed ("Failed to initialize simulator by InitializeRequest"). The workaround is to run the acb
half under play_launch on 8082.

**What changes.** An ego is up when an agent has registered it with the relay (the relay's
query, `scensim.stack.is_registered`), whatever launched it. Before starting a stack with an
ego, `stack_up` (and the stack's plan, for testbenches) asks the relay; if the entity is
registered, or the relay cannot be asked, it refuses, naming the agent it found (or why it could
not ask) and the command to stop or keep it. It never restarts a running stack to add an ego.

**Approaches.** By the relay's registration (pick: it is what SSv2's run needs, and it does not
care about the launcher, which keeps `launcher: ros2` working); by `ego_ready` in the ego's
domain (needs the ego's RMW, which a Cyclone check would miss on zenoh: exactly this failure);
by the web port, today's (fails for ros2 launch and for any launcher without a web UI).

**Stays refused.** Starting an ego when one is registered; restarting a stack without saying
what it stops; a stack with an ego while another stack's relay on the seat holds the entity.

**Tested without hardware** (the red test first): a fake relay on a local port answering
`registered: true` for `ego`, no play_launch on the ego's web port; `stack_up` with a stubbed
`just` refuses and starts nothing (the stub records its calls); answering `false` starts it;
the relay unreachable refuses. Plain bash and Python, no ROS.

### Found on the way, not in scope

- Issue 252: the world server runs in the ego domain by design (Isaac's rig publishes there);
  CARLA's has no ROS client, so it is harmless there. On Isaac a pilot on another RMW would not
  see its own car: item A refuses `rmw: zenoh` on Isaac until the rig follows the pilot's RMW.
- Issue 253: `carla_up.sh` discards `carla_health.py`'s output, so a missing `carla` module in
  the system python3 reads as CARLA down.

## Steps

| Step | What | Owner | Status |
|---|---|---|---|
| E | ego detection by the relay; never a second ego unannounced (red test first) | for 133 | planned |
| A | a pilot's RMW and domain; host settings for zenoh; the router lock | 243 | built 2026-12-02 (branch 096-a; the CARLA lane and 241's Autoware-on-zenoh acceptance to come) |
| B | container mode and play_launch config per pilot | for 133 | planned |
| C | `external:` parts of an autoware pilot; `describe`; G34 for it | for 133 | planned |
| D | the demo's split as a testbench, measured on the demo hosts, predictions first | the demo hosts with 241 | planned |

E is first: it is small, and it is the failure the demo hit. A and B are independent; C needs
A's readiness on the pilot's RMW; D needs A to C.

## Decisions (the user, 2026-12-02, through 133)

1. **`describe:` is optional.** A run of an `external:` pilot without it is recorded as
   `external: undescribed`, and a claim refuses such runs.
2. **A fixed domain is a project setting**, the pilot's `domain:` key. Two checkouts on one host
   are held apart by the router lock (`zenoh-<router>-<domain>`).
3. **One zenoh router per host**, linked router to router to the other host's: the host
   setting `zenoh.router` names it.
4. **Remote start and a pilot-host stack** (C's approach 3, D's alternative) are a later phase
   of their own, not this one.

## Exit

The demo's split runs scenarios as a testbench with `scensim run` on the demo hosts; each run
records the ego's RMW, domain, container mode, play_launch config hash, which parts the stack
started, and the outside part's `describe` output; no path starts a second ego unannounced; every
item's tests pass on a gate host without the demo's hardware.
