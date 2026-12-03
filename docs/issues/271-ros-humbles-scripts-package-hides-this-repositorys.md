# 271: ROS Humble's `scripts` package hides this repository's scripts/

**Status:** fixed (118, 2026-12-03; by title: "issue 271: red, scripts.pytest_shard hidden ..." and "issue 271: the shard plugin by its own name ..."). **Severity:**
medium: `just test` fails before any scensim test on a host whose ROS has the package.
**Found:** 2026-12-03, by 118, in the issue 270 gate (d2f1b75c) on newslab-server-118.

## What happened

```
ERROR collecting scripts/test_pytest_shard.py
E   ModuleNotFoundError: No module named 'scripts.pytest_shard'
```

## Cause

ROS Humble on newslab-server-118 has a regular package named `scripts`
(`/opt/ros/humble/local/lib/python3.10/dist-packages/scripts/__init__.py`). With ROS sourced, it
comes before this repository's `scripts/`, a namespace package (no `__init__.py`), and hides it:
`scripts.pytest_shard` is looked for in ROS's package. `test_pytest_shard.py` imports it so, and
`just test shard:=` loaded it as `-p scripts.pytest_shard`, so both fail on such a host. The CI
image and newslab-server-241 do not have the package, which is why the queue lane and 241's gates
passed.

## Fix

The plugin is used by its own name from `scripts/`: `just test shard:=` puts `scripts/` first on
`PYTHONPATH` and loads `-p pytest_shard`, and the test imports `pytest_shard` the same way. The
red commit runs the plugin's tests with a `scripts` package ahead on `PYTHONPATH`, as on 118.
Checked with ROS sourced on 118: `just test only:=scensim shard:=3/3` ran 431 passed, 1 skipped,
865 deselected.
