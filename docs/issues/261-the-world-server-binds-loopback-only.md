# 261: the world server binds loopback only; a LAN bind setting

> **On GitHub:** [#54](https://github.com/NEWSLabNTU/scensim/issues/54) since the cutover (2026-12-03). This file is history (doc-261); findings go there as comments.

**Status:** open (fix on branch `world-bind-lan`: scensim and scensim_carla_world).
**Severity:** medium. A scenario side on one machine cannot drive CARLA on another through the
world protocol, so a host with the GPU cannot serve CARLA "as a service" to the stacks of other
hosts; the RTSS@Work demo's two-host split (CARLA on a laptop, Autoware on an AGX Orin) cannot
move its scenario side off the CARLA host. **Found:** 2026-12-03, by rtss laptop, for the RTSS@Work
booth (the user's goal: "the CARLA on the laptop should work as though it's on a cloud service ...
employ the scensim's simulator interface").

## What happens

scensim_carla_world binds its world REP at a literal:

```rust
let endpoint = format!("tcp://127.0.0.1:{port}");   // main.rs
```

and the sensor-release channel's default endpoints are loopback too
(`tcp://127.0.0.1:<ssv2_port + 1>`, `+ 2`; scensim_core config.rs). The launch files that start the
bridge beside it dial the same literal (`carla_simulation.launch.xml`'s `world_endpoint`,
`stack.launch.py`'s CARLA branch). No host setting, environment variable or launch argument changes
the bind address, so a bridge on another host gets `Connection refused` on the world port, and a
sensor bridge there (acb_bridge) cannot hear a release notice.

## What it should do

One setting, `world.bind` (host.yaml; `WORLD_BIND`; `world_bind:=`), default `127.0.0.1`, so every
current setup binds as before:

- the world REP binds `tcp://<world.bind>:<port>`;
- the sensor-release channel follows it (its derived loopback endpoints move to the bind host; a
  config file that names them keeps them), so one setting serves both;
- a non-loopback bind logs a `WARN` naming the address;
- the bridge the stack starts beside the world server dials the bind host, or `127.0.0.1` when the
  bind is loopback or every interface (`0.0.0.0`).

**The world protocol has no authentication.** Whoever reaches the port drives the CARLA (spawns,
moves, despawns actors, ends runs). The docs say a non-loopback bind is for a trusted, isolated LAN
only, never a routed or shared network.

A remote client that dies without releasing the world is never provably gone to the server (it
checks a client's process only on its own host, `scensim_core::world_client::is_gone`), so the next
client waits for the lease, 15 s (`world_server::LEASE`). Documented, not changed.

## Out of scope

scensim_isaac_world, which binds the same way by another path: its world server calls
`scensim_world_server.server.bind(port)` (scensim_world_protocol), whose `host` defaults to
`127.0.0.1` and is never passed. Its pin is in flight elsewhere; it gets its own item. Also out of
scope: starting a remote world server (roadmap 096's later phase).
