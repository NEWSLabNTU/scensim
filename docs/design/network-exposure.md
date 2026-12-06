# Network exposure: every listener binds loopback by default

Design for issue #179. Status: **approved by the user (2026-12-06, all five decisions below, as
proposed; relayed by scensim 133), and built**: scensim (bridge, relay, stack, recipes, docs),
scensim_carla_world (the tick gate's WARN), acb and aib (their web UIs).

## The problem

A stack listens on several ports. None of them has authentication. Three of them listen on
**every interface** by default, on every stack, not only on a stack set up for a LAN:

- the bridge's SSv2 port (5555);
- the relay's agent port (5560);
- most recipes' play_launch web UIs.

Anyone on the network who can reach the host can do the following:

- drive the bridge with SSv2 requests: spawn, move and despawn entities, and step the world;
- register as the ego's vehicle agent on the relay;
- start, stop and read nodes through a web UI.

#85's LAN run found the first two on its scenario host.

The world servers already do this right. They bind 127.0.0.1 unless `world_bind` (or
`WORLD_BIND`) names another address, and then they log a WARN; #85 confirmed this over a LAN.
This design applies the same rule to every listener.

## Rule

1. Every listener scensim opens binds **127.0.0.1 by default**.
2. A listener that a peer on another host legitimately needs gets **one explicit setting** to
   bind elsewhere, as `world_bind` does.
   - A setting that is a host setting is an environment variable or a `host.yaml` key.
   - A launch argument carries it into the launch.
3. A non-loopback bind logs the world server's WARN, naming the listener and the address:
   `<listener> <addr>: served beyond this host, without authentication; use it only on a
   trusted, isolated network`.
4. A listener that no peer on another host needs gets **no** opt-in. Fewer settings to get
   wrong.
5. Each component has a test that its default bind is loopback. The test follows
   `scensim_carla_world`'s `world_bind_defaults_to_loopback_and_param_beats_env`.

## The listeners (scensim main 185990be)

| # | listener | protocol, default port | binds today | who connects | from another host? | proposal |
|---|---|---|---|---|---|---|
| 1 | bridge, SSv2 (`scenario_world_bridge` `zmq_server.rs`) | ZMQ ROUTER, `SSV2_PORT` 5555 | **every interface** (`tcp://*:{port}`, not settable) | SSv2's traffic_simulator; it always dials `localhost` (`configuration.simulator_host`), and the interpreter never overrides it | **no** | bind `tcp://127.0.0.1:{port}`; **no opt-in** |
| 2 | relay, agents (`scenario_agent_relay`) | TCP, `AGENT_PORT` 5560 | **every interface** (`agent_host` default `0.0.0.0` in `relay_node.py`, `server.py` and `relay.launch.xml`; no launch passes another) | the stack's own agents dial `tcp://localhost:{port}`; an agent or autopilot may run on another host (agent SDK, "your autopilot") | **yes** | default `127.0.0.1`; opt-in: host setting `relay.bind` (`host.yaml`) / `RELAY_BIND`, passed as `agent_host`; WARN |
| 3 | CARLA world server REP | ZMQ REP, `WORLD_PORT` 5591 | 127.0.0.1 | the bridge | yes (#85) | **as is** (`world.bind`) |
| 4 | Isaac world server REP | ZMQ REP, `ISAAC_PORT` 5590 | 127.0.0.1 | the bridge | yes | **as is** (`--world-bind`) |
| 5 | sensor release notify (PUB) and ack (PULL), CARLA world server | ZMQ, `SSV2_PORT`+1, +2 | 127.0.0.1; they follow a non-loopback `world.bind` | acb_bridge on the ego's host | yes | as is, plus fix gotcha A (below) |
| 6 | tick gate, CARLA world server | UDP, off by default; the stack uses `SSV2_PORT`+6 | off. When on: `SCENSIM_TICK_GATE`, which the stack sets to `127.0.0.1:{port}` for an attachment that needs the gate | scensim attachments (`CommandGate`); external followers (ns-3, junction harnesses), possibly outside scensim's network namespace | yes (another namespace) | the stack's default stays 127.0.0.1; opt-in: host setting `tick_gate.bind`, which the stack honours instead of overwriting the variable; WARN (gotcha B) |
| 7 | play_launch web UIs (justfile: scenario +1, ego +2, simulation side +4, Isaac world +5, `bg-av`; acb's and aib's justfiles; acb's `run-*.sh`) | HTTP, `SCENSIM_WEB_PORT`+n, 8080, 8086 | **every interface** (`--web-addr 0.0.0.0:...`, a literal in each recipe) | a browser | sometimes (remote viewing) | `127.0.0.1` by default. Opt-in: host setting `SCENSIM_WEB_HOST`, the same variable in acb's and aib's justfiles. The project workflow's launcher already uses 127.0.0.1 (`scensim/launcher.py`) |
| 8 | CARLA's RPC, streaming and Traffic Manager | TCP 2000-2002, 8000 | every interface (CARLA's own; no bind option) | the world server; acb_bridge on another host | yes | **no change possible in code**; documented (below) |
| - | ROS 2 / DDS | - | the localhost Cyclone profile (`cyclonedds-localhost.xml`) by default | nodes on the host | - | as is (zenoh, optional, out of scope) |

Not listeners: `seat.py`'s `port_free` binds `0.0.0.0` to test a port and closes it at once.
Loopback probes in `scensim_agent` stay as they are. Nothing was found in aib's runtime, the Isaac
world server (it has no release sockets), Kit livestreaming, `scensim_batch`,
`scensim_sampler`, `autoware_sim_vehicle` or `sim_vehicle_ecu`.

## Gotchas found on the way

**A. The release channel with a specific `world.bind` address.**
- When `world.bind` names a LAN address, the world server moves its release sockets to that
  address.
- But `stack.launch.py` still gives the ego's acb on the same host `tcp://127.0.0.1:{ssv2+1/+2}`,
  where nothing listens.
- With `0.0.0.0` this happens to work, because the release sockets stay on loopback.
- Fix: the stack hands the same-host acb the host the world server bound, as it already does for
  the world REP.

**B. The tick gate overwrites the user's setting.**
- `docs/design/time-and-ticking.md` tells a follower outside the namespace to use
  `SCENSIM_TICK_GATE=0.0.0.0:7410`.
- The stack overwrites that variable with 127.0.0.1 whenever it sets the gate itself.
- Fix: the stack honours `tick_gate.bind`.
- Fix: the doc names a specific address over `0.0.0.0` and mentions the WARN.

## CARLA's own ports

CARLA 0.9.16 binds 2000-2002 and the Traffic Manager on every interface and has no option to
change that. scensim cannot fix this in code. The getting-started pages state it, next to
`world.bind`.

On a shared LAN, a host firewall rule is the only control, and it needs root:
- allow the CARLA ports only from the hosts that need them;
- keep loopback open.

scensim's own runs keep CARLA's clients on the same host, except acb on a remote ego host.

## Migration

Code (one component per commit, a red test first):

- `scenario_world_bridge`: bind `tcp://127.0.0.1:{port}`.
- `scenario_agent_relay`: `agent_host` default `127.0.0.1` in `relay_node.py`, `server.py` and
  `relay.launch.xml`. It is the same argument with a new default, not a rename, so "no shims"
  does not apply.
- `scensim` (`config.py`, `stack.py`) and `stack.launch.py` / `simulation.launch.xml`:
  - `relay.bind`, passed as `agent_host`;
  - `tick_gate.bind`;
  - gotcha A.
- The justfiles (this repo, acb, aib) and acb's `run-*.sh`: `--web-addr
  ${SCENSIM_WEB_HOST:-127.0.0.1}:...`.
- A shared WARN for a non-loopback bind in each component that binds.

Docs:

- `docs/getting-started/carla.md` and `isaac.md`: add the relay's bind and CARLA's own ports next
  to `world.bind`.
- `docs/reference/host-settings.md`: `relay.bind`, `tick_gate.bind` and `SCENSIM_WEB_HOST`.
- `docs/reference/agent-sdk.md`, `docs/how-to/your-autopilot.md` and
  `docs/design/scenario-authoring.md`: an agent on another host needs `relay.bind` on the
  simulation host.
- `docs/design/time-and-ticking.md` (gotcha B).
- `docs/design/ssv2-launch-configuration.md` and `multi-instance-architecture.md`: their
  `--web-addr 0.0.0.0` examples.
- CLAUDE.md: its web-UI port paragraph. This needs the user.
- The release notes: what changed for whom.

Who notices:
- **A remote agent on the relay** stops connecting until the simulation host sets
  `relay.bind`. The release notes and the relay's refusal message (a connect refused) are the
  signal.
- **A remote browser on a web UI** needs `SCENSIM_WEB_HOST` (or an ssh tunnel).
- Nothing else changes: SSv2 already dials localhost, the world servers and release sockets are
  already loopback, and the stack already sets the tick gate on loopback.

## Decisions (the user approved each as written)

1. **Web UIs on loopback by default**, with remote viewing through `SCENSIM_WEB_HOST` or an
   ssh tunnel?
2. **The bridge's SSv2 port with no opt-in at all**, because SSv2 always dials localhost? The
   alternative is a `ssv2.bind` setting kept for symmetry.
3. **The relay's opt-in as a host setting** (`relay.bind`, like `world.bind`), with the WARN?
4. **The tick gate**: does the stack honour a `tick_gate.bind` host setting instead of
   overwriting `SCENSIM_TICK_GATE`?
5. **CARLA's ports**: is documentation plus a recommended firewall rule enough, given that
   scensim cannot change CARLA's bind?
