# 260: the scensim pytest lane loads the user site

**Status:** fixed on stack9 (243, 2026-12-03): every Python test lane of `just test` runs with
`PYTHONNOUSERSITE=1` but three named ones, and a static check keeps it so. **Severity:** high. The
gate fails on any host with a numpy 2 in `~/.local`, whatever the code; stack 9's first gate did.
**Found:** 2026-12-03, by 243, in stack 9's gate (938907c8) on newslab-server243.

## What happened

```
gate FAILED 938907c83f2a0a7bb8a65d7ff9a298ee066f3dd1 at test: `just test` exited non-zero
```

`just test` ran `python3 -m pytest -q src/scensim/test` with the user site on. Collection stopped
at `test_search_seats.py`, which imports `scensim.search_seats`, which imports
`scensim_sampler.gates`, which imports `scipy.stats`:

```
E   ValueError: numpy.dtype size changed, may indicate binary incompatibility. Expected 96 from C header, got 88 from PyObject
```

The gate runs each step under `env -i` but keeps `HOME`, so Python's user site is on. On this
host `~/.local` holds numpy 2.2.6 (pip --user, since 2026-10-22), and the system's scipy 1.8 is
built against numpy 1.x. The import arrived with issue 254 (main 268779ba); main itself fails the
gate on such a host. The sampler lane met the same failure before and runs without the user
site; so do the RoboRacer, agent, batch and Isaac lanes, each with a comment naming the error.
The other lanes had no such import yet, and kept the user site by default.

## The rule and its exceptions

Every Python test lane (`python3 -m pytest` or `python3 -m unittest`) of `just test` runs with
`PYTHONNOUSERSITE=1`. `scripts/test_user_site_rule.py` checks the recipe statically, so it fails
on any host, with or without a numpy 2 in `~/.local`. Three lanes keep the user site, by name:

- the second `test_record.py` run, where a jsonschema 4 or later checks the record's schema (the
  system's 3.2 skips those tests);
- `src/scensim_launch/test`: play_launch is installed with pip --user by design (0.41.2 here),
  and its launcher tests spawn `~/.local/bin/play_launch`, which inherits the variable and cannot
  import its own package. Without the user site, 10 tests skip ("play_launch >= 0.30 needed")
  and `test_launchers_parity` fails;
- `scripts/test_coop_pilots_dir.py` and `scripts/test_crossing_aw_score.py`, split out of the
  scripts lane into their own: they import the CARLA client (`arena`, `crossing_aw`), also
  installed with pip --user, and without the user site 14 of their tests skip.

A guard keeps the exceptions honest: collecting each of them must import neither scipy nor torch,
the modules a numpy 2 in the user site breaks (scipy here; torch with "_ARRAY_API not found").
numpy itself is allowed: `test_svl_to_carla` imports it through `scripts/svl_import`, and either
numpy serves it.

## Measured before the fix (stack 9's built gate tree, under the gate's environment)

Without the user site: `src/scensim/test` 1284 passed, 5 skipped; the scripts lane 219 passed,
14 skipped (233 passed with it: the CARLA client's 14, hence their own lane, 22 passed with the
user site and no scipy or torch collected); `src/czp/test` 86 passed; the world server's unittest OK;
`src/autoware_sim_vehicle/test` 139 passed (the same with the user site); the scenario vehicle
lane 10 passed (the same). `scensim_launch` without it: 1 failed, 423 passed, 13 skipped; with
it: 435 passed, 2 skipped.

## Fix

Doc, then the red (`scripts/test_user_site_rule.py`, in the scripts lane: the two rule tests
failed on 7 lanes, the guard and the parser test passed), then `PYTHONNOUSERSITE=1` on those 7
lanes, with the CARLA client's two scripts tests in a lane of their own. The user-site numpy stays: other work on the account may use it, and the lanes no longer
see it.
