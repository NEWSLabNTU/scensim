# 250: a kind none pilot cannot serve SSv2's Autoware ego

**Status:** closed 2026-12-03 by roadmap 096 C (36bb00f0), in another shape than the one asked: `external:` parts on an `autoware` pilot, not `kind: none`; a remote start stays a later phase (096's decision 4). **Severity:** medium. A testbench
cannot run a scenario whose `Autoware` ego is driven by an Autoware stack started outside the
stack (by hand, on another host, or by another tool), although the developer path does exactly
that (`just run ego_launch:=none` and `just ego-av`). **Found:** 2026-12-02, moving a
safety-island demo from scenario-world-bridge to scensim v0.2.1, as the way around issues 248
and 249; checked again on main fe81560c.

## What is seen

`testbench check` (main fe81560c, `src/scensim/scensim/project.py`, G34) refuses an entity
with the controller `Autoware`, under a managed ego, bound to a pilot of `kind: none`:

```
entity ego (controller Autoware) is bound to pilot ego of kind none, which starts no vehicle
side; SSv2's Autoware ego needs one
fix: pilots: {ego: {kind: autoware}} in testbench.yaml; or, for a process of your own, the
scenario's <Controller name="agent"> on that entity
```

The finding is right that `kind: none` starts no vehicle side. But the vehicle side need not be
the stack's: `just ego-av` starts acb_bridge and the vehicle agent with Autoware, outside any
stack, and a scenario of the developer path drives it (scenario-world-bridge and scensim v0.2.1,
the demo's acts). The suggested fix changes the scenario (`agent` is not SSv2's managed ego),
which the demo's acts cannot: they rely on SSv2's Autoware controller (its `maxSpeed`
property, the engage and the route).

## Why it matters

An external ego is how a team runs an autopilot the stack cannot start: on another RMW or with
other launcher settings (248, 249), on a second machine, or under its own supervisor. Without
it such a team stays on the developer recipes and does not get the testbench's runs, results
and claims.

## What a fix needs (for the design call)

- A pilot kind, or a `kind: none` option (`vehicle_side: external`), that accepts SSv2's
  `Autoware` controller when the stack does not start the vehicle side, and says so in the run's
  provenance.
- Readiness for it: the relay's `registered` for the entity, and, for an Autoware ego, a
  `ready:` command the user gives (an `ego_ready` in the ego's own domain and RMW, 248), since
  the stack cannot tell when an outside Autoware can take a route.
- The release endpoints (`release_notify_endpoint`, `release_ack_endpoint`) and the relay port
  the outside vehicle side must use, printed by `scensim seat show` for the seat.
- What happens at an episode change: the stack respawns its own pilots; an outside ego must be
  restarted by its owner, and the run should refuse it until it has re-registered.

No code change is proposed here.

## Closed by roadmap 096 C

| Part above | Status |
|---|---|
| a pilot that accepts SSv2's `Autoware` controller when the stack does not start the vehicle side, said in provenance | closed, as `external: [driver]` or `external: [vehicle_side, driver]` on an `autoware` pilot (G34 holds for `kind: none`); each run records `provenance.external` and `describe:`'s JSON, and a claim refuses an undescribed one (36bb00f0) |
| readiness: the relay's `registered`, then an `ego_ready` on the ego's own RMW and domain | closed: `scensim.stack external-ready` (36bb00f0), on the pilot's middleware (096 A, issue 248) |
| the relay port and release endpoints for an outside vehicle side, from `scensim seat show` | closed: `seat show` prints them per seat |
| an episode change | closed for what the stack owns: it never starts an outside part, at an episode change either; restarting the outside part is its owner's (a remote start is 096's later phase) |
