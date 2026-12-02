# 242: a pipe into grep -q fails at random under pipefail

**Status:** fixed 2026-12-02 (241, number from 133): every pipe in the inventory
searches a captured string or reads to the end. **Severity:** medium. A script refuses or
misreads at random on a correct input; gate_clean.sh refused registered gate worktrees, and the
same pattern sits in the stack bring-up's checks. **Found:** 2026-12-02, by 241, cleaning landed
gate trees with `just gate-clean <sha> dir:=<dir>`.

## What happened

`scripts/gate_clean.sh` (`set -euo pipefail`, line 32) checks a `dir:=` argument against the
repository's worktrees (line 94, main 8fc5fecb):

```bash
git worktree list --porcelain | grep -qxF "worktree $dir" \
    || { echo "$dir is not a worktree of this repository: refused"; exit 1; }
```

On 2026-12-02 it refused `/var/tmp/aeon/gate-8fc5fecb` and `/var/tmp/aeon/gate-0e6d772d`, both
registered worktrees (`git worktree list` named them), on several attempts; each went through
on a retry with nothing changed in between.

## Cause

`grep -q` exits at its first match without reading the rest of its input. If the producer
is still writing at that moment, its next write gets SIGPIPE and it exits 141. Without
pipefail a pipeline's status is grep's (0, found); with pipefail it is the last non-zero
status, the producer's 141, so the `||` branch runs as if nothing matched.

Whether it happens depends on timing. The main checkout's porcelain list is 5765 bytes for 56
worktrees on 241 today, which git writes in more than one write(2). A worktree named in the
first buffer is found, grep exits, and git's next write fails, unless git finished first. So
the refusal comes and goes from run to run, and grows likelier as worktrees accumulate. An
input that fits in one write never fails, which is why short outputs such as `echo "$cherry"`
have not been seen to.

`cmd | head -1` has the same race: `head` exits after one line. In a command substitution
under `set -e` the assignment then fails and the script exits silently, with no message.

## The inventory

Every pipe into a reader that can exit early (`grep -q`, `grep -m`, `head`) in a script that
sets pipefail, under scripts/ and in the justfile, at 8fc5fecb:

| where | pipe | effect when it fires |
|---|---|---|
| gate_clean.sh 94 | `git worktree list --porcelain \| grep -qxF` | refuses a real worktree (seen) |
| gate_clean.sh 122 | `git for-each-ref --contains ... \| head -1` | exits silently (`set -e`) |
| gate_clean.sh 173, 189 | `echo "$cherry" \| grep -q '^+'` | reads a rebased commit as landed, or the reverse |
| stack_up.bash 27 | `tr ... \| grep -qE` (stack_on_port) | misses a stack on the port and starts a second |
| stack_up.bash 35 | `ss -ltn \| grep -q` (listening) | misses a listener |
| release/check_links.sh 80, 81 | `echo "$o" \| grep -qE`, `... \| head -5` | misses an unresolved library |
| release/check_links.sh 94, 97 | `head -n1 "$f" \| grep -qE` | misses a script or an env shebang |
| release/check_links.sh 138, 143 | `grep ... \| head -N \| ...` | exits silently (`set -e`) |
| coop/u3_aw_grid.sh 49, 50, 61, 62 | `ss -ltn \| grep -q` | refuses or waits on a port wrongly |
| jazzy/check.sh 48 | `just --version \| grep -qE` | installs just again |

stack_up.bash is sourced by carla_up.sh and isaac_up.sh, both `set -euo pipefail`.
u3_aw_grid.sh sets `-uo pipefail` at line 23 and its later `set -u` does not clear it.
jazzy/check.sh's line runs in an inner `bash -c` that sets only `-e`, so it cannot fire there;
it is fixed anyway, so the check below holds without exceptions.

Read and left alone: the same pattern where pipefail is not set (justfile recipes, which set
`-e` or `-u` only; run_050_set.sh; coop/*_run.sh; install_hooks.sh), and pipes whose status is discarded by `|| true` with the first line
still correct (gate_clean.sh 128 and 197, release/test_relocate.sh 42 and 52,
release/check_autoware_side.sh 94).

## Fix

Capture the producer's whole output first, then search it: `out=$(cmd)` and
`grep -q pattern <<< "$out"`. A here-string is not a pipe, so nothing can be cut off and the
status is grep's own. Where only the first lines are wanted, a reader that reads to the end (`sed -n 1,5p`)
replaces `head`; for a file's first line, `read` from the file; for the first ref,
`git for-each-ref --count=1`. Every instance in the table, in one commit.

The red test runs gate_clean.sh with a `git` on PATH whose `worktree list --porcelain` prints
the real list and then 2 MB more, so the writer is always still writing when grep exits; it
refused every time without the fix. A second test reads every script under scripts/ that sets
pipefail, and stack_up.bash, and fails on any pipe into `grep -q`, `grep -m` or `head` whose
status is not thrown away with `|| true`.
