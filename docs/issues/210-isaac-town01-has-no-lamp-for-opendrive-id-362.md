# 210: Isaac's world server finds no lamp in Town01, so conformance's lamp (OpenDRIVE id 362) is refused

**Status:** open, unowned (filed by 139 with issue 204's Isaac landing; number from 133,
2026-11-29). **Severity:** low. Conformance on Isaac's Town01 fails one check that is not
about the change under test. A scenario that sets that signal on Isaac would be refused the
same way. **Found:** 2026-11-29, 139, running `scensim_world_check conformance` on Isaac 6.2
Town01 for issue 204.

## What happens

The check "a lamp shows the colour it was set to" picks a signal from the map it is given
(`--map`, Town01's directory) and sets it. The Isaac world server refuses it:

```
FAIL  a lamp shows the colour it was set to: OpenDRIVE id 362: refused: no lamp for OpenDRIVE id(s) 362
```

It is not issue 204's. On the base, scensim_isaac_world 72a85631 with
autoware_isaac_bridge ecdc8cb (no INITIAL_SPEED), the same run fails the same check, 32
passed and 1 failed. With issue 204's change the run is 40 passed, and this is the one
failure. The other lamp check, "a lamp the server does not have is refused", passes.

## What is known (243 and 139, 2026-11-29)

- **The asset has the lamp.** The world loaded was `Town01_physics.usda` (from
  `SCENSIM_CARLA_USD`, the host's copy), which sublayers `./Town01.usd`. Both files match the
  carla-0.9.16-isaac-usd dataset's MANIFEST by SHA-256. Opened with pxr, the stage has
  defaultPrim `/Root` and 36 lamps carrying `omni:simready:signalID` 360 to 395, among them 362
  at `/Root/Intersections/TrafficLight3`.
- **The server finds none.** At each LoadWorld, the world server logs `traffic signals: 0 of 29
  matched to the world's 0 lamp(s) (0 by signal id, 0 by position; 0 lens(es))`, then `no lens
  found to make the lamp materials from`, with the town referenced under `/World/env`. It does
  so on the base and with issue 204's change alike.

So the lamps are lost between the asset and the server's lamp discovery: in the reference to
`/World/env` (the defaultPrim `/Root` remapped) or in what the discovery traverses. 243 is
investigating.
