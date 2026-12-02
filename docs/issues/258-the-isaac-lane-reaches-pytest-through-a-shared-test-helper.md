# 258: the Isaac lane reaches pytest through a shared test helper

**Status:** fixed 2026-12-03 (241, number from 133): the rule follows the lane's test imports;
the helpers are pytest-free. **Severity:** high: every gate on 241 has
failed since main 8c18b7a0 (stack 5), on any change. **Found:** 2026-12-03, by 241, in the gate
of roadmap 096 C (c8d9b203).

## What happened

The Isaac-Python lane (`scripts/isaac_lane.sh`, issue 186) runs scensim_isaac_world's,
scensim_sampler's and scensim_batch's suites in Isaac's own Python. On 241 it failed:

```
ERROR: test_agreement_outcome (unittest.loader._FailedTest.test_agreement_outcome)
  File ".../src/scensim_batch/test/test_agreement_outcome.py", line 20, in <module>
    from test_truth import END, EP, entity, frame, write  # noqa: E402
  File ".../src/scensim/test/test_truth.py", line 5, in <module>
    import pytest
ModuleNotFoundError: No module named 'pytest'
```

`test_agreement_outcome` (de45cfcc, issue 239's follow-up, landed with stack 5) borrows the
truth-file helpers of scensim's `test_truth`, which imports pytest at the top. scensim's tests
may use pytest; the lane's may not (issue 090's convention).

## Why it passed elsewhere

The lane runs Isaac's venv Python with `PYTHONNOUSERSITE=1`, so what it can import is the venv's
own site-packages. Isaac Sim 6.2's venv on 139 and 118 has pytest installed (133, 2026-12-03:
venv site-packages, `include-system-site-packages = false`; 139 measured it: pytest 9.2.0 in
`/mnt/wd/aeon/isaac-sim-6.2/venv`, its dist-info dated 2026-11-21, when roadmap 095's M2 added it
for aib's Isaac tests); 241's
(`/mnt/evo/aeon/isaac-sim-6.2/venv`) has none. So stack 5's gate on 139 passed the lane, and
241's fails it. The convention held only where pytest happens to be missing.

`scripts/test_isaac_lane.py`'s rule, "the lane's suites import no pytest at the top level",
reads only the lane's own files, so a helper reached through `sys.path` escapes it.

## Fix

1. Tests first: the rule follows each lane test's imports of other test modules (any
   `src/*/test/<name>.py`), transitively, and fails on an unguarded top-level pytest import
   anywhere on that path, naming the chain. It fails on main (test_agreement_outcome →
   test_truth).
2. The truth-file helpers (`entity`, `frame`, `write`, `EP`, `END`) move to a pytest-free module,
   `src/scensim/test/truth_files.py`; `test_truth` imports them from there (its importers keep
   working), and `test_agreement_outcome` imports `truth_files`.
3. No runtime blocker in the lane. A `sys.meta_path` guard that makes pytest unimportable would
   make every host behave like 241, but it would also skip `test_installed` (the one lane test
   that uses pytest, behind its `SkipTest` guard) on the hosts that can run it today. The static
   rule makes the lane's import graph pytest-free on every host, through `just test`, which runs
   everywhere; `test_installed`'s guarded skip stays the one host difference, by design.
