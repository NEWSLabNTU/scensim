# 236: a run does not record whether Autoware ran its fix overlay

**Status:** fixed 2026-12-02 (243; on the testing framework branch, lands with it).
**Severity:** medium. Two runs of an autoware pilot, one with the Autoware fix overlay and one
on stock packages, had the same provenance, so a claim (testing framework step 2) could not tell
them apart: they are two systems under test. **Found:** 2026-12-02, issue 235.

## What happened

An autoware pilot sources the fix overlay (`third_party/autoware_overlay`, or the host settings'
`autoware.overlay`; roadmap 042: blind_spot, NDT's step reversal, pose_instability_detector's
negative time) when it is built, and stock Autoware 1.5.0 otherwise, with a warning in the
pilot's console. Nothing reached `result.json`. `provenance.overlays` is each pilot's own extra
workspaces (G60), not this overlay.

In issue 235, 4 runs (2026-11-27 and 12-01, two stacks on host 241) ended with
pose_instability_detector's issue 027 crash ("cannot store a negative time point in
rclcpp::Time"); both stacks' consoles said "Autoware overlay not built; running stock Autoware"
(241, from the logs). Their `result.json` named the same system as a run with the fix.

## The fix

`scensim_autoware_overlay_source` (scripts/autoware_overlay.bash) prints one line saying what it
sourced, on every path: `scensim: autoware overlay: overlay <its built revisions>` (or
`overlay unstamped` for an overlay without `.scensim_overlay_rev`), or `scensim: autoware
overlay: stock (<why>)` (`not built`, `autoware_overlay:=false`, another Autoware release).
`scensim.autoware.overlay_state` reads the last such line of a pilot's console (a respawned
pilot sources again), the run records it per autoware pilot as `provenance.autoware_overlay`,
and the claim's system under test names it (`pilot.autoware_overlay`), so a claim refuses a run
on the other Autoware. Consoles from before this change have no such line: those runs record
none and cannot join a claim that names one.

Tests: src/scensim/test/test_autoware_overlay_state.py (the script's line on each path, run in
bash; the console's last line; a run's record; the system under test), red first.
