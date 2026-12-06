<!--
Open this as a draft. Mark it ready only when the local gate below has passed: marking ready puts
it in the merge queue once CI has passed (docs/design/pr-workflow-and-github-issues.md).
-->

## Issue

<!-- One line. `part of #N` while work on #N remains after this merges; `closes #N` only when
this merge completes it. A docs-only change still names its issue. -->
part of #

## What and why

<!-- The change and the reason for it, in a few sentences. Measurements, predictions and their
scoring belong in the issue's comments, not here. -->

## Local gate

<!-- Run `just gate <head sha>` on a lab host (the CARLA and Isaac lanes run there, not in CI;
the gate is CPU-only, and `just gpu-test <gpu>` runs the CUDA tests, issue 269) and replace
the placeholder line below with the gate's summary line, exactly as printed
(also in <gate dir>/gate.txt). CI checks that the gated commit's change outside the
documentation is this PR's change (the patch-id of its diff from the merge-base): a rebase that
applies cleanly keeps the attestation, a rebase that resolves a conflict in code needs a new
gate and a new line, and docs commits added after the gate change nothing. Documentation is the
queue lane's (scripts/ci_docs_only.py): a .md file under docs/ or at the top level, or a
template, that no test reads. A docs-only PR needs no line. A draft needs
none yet: the check reports "not yet" and passes, and requires the line once the PR is ready.
A `gate FAILED` line never counts. Push the gated commit (its branch) before pasting the line,
so CI can fetch it. CI reads the body as it is now and editing it re-runs the check, so fixing
the line needs no new push. A flaky test: quarantine it in .github/quarantine.txt with its
issue, never deselect it. -->

```
gate ok <40-hex sha> tree <tree8> on <host> <time>: <the rest of the gate's line>
```

## User decision needed

<!-- If this change waits for a decision by the user (a behaviour change, a design decision,
anything outward), say what is to be decided and keep the PR a draft with the label
S-needs-ruling. Otherwise write "none". -->
none
