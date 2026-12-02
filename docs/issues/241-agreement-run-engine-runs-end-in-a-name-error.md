# 241: agreement_run's engine runs end in a NameError

**Status:** fixed 2026-12-02 (243, assigned by 133). **Severity:** medium. Every engine run of
the agreement table (`agreement_run.py --engine A`, the batch ego on aib's PhysX vehicle, 092
K2.4) replayed to its end and then raised `NameError: name 'truth' is not defined` before
writing its row. **Found:** 2026-12-02, by pyflakes while fixing issue 238.

## What happened

092 K11b (b49efe26) added `--truth-out`, the batch's truth export, to the `--ego-from-truth`
path, and with it two lines at the end of main()'s engine path, `if truth is not None:
truth.write(a.truth_out)`, where no `truth` exists (it is a local of `from_truth`). No test runs
the engine path: it needs Isaac, so nothing noticed. The `--ego-from-truth` path, the one the
092 replay survey and K10/K11 use, was not affected.

## The fix

The two lines are gone; `--truth-out` without `--ego-from-truth` is refused up front ("--truth-out
is written only with --ego-from-truth") instead of being ignored, since an engine run has no
played-back truth to export.

Tests: src/scensim_batch/test/test_agreement_engine_row.py drives main()'s engine path on CPU,
with Isaac, the environment and torch as stand-ins: the run reaches its row (red first, with the
NameError at agreement_run.py:332), and `--truth-out` on an engine run is refused.
