# 191: landing gates are per-peer scripts; one skipped `just check`, and 187, 188 and the 9-oktas change landed without fmt or clippy

**Status:** open. The immediate fix lands with this record (c7a45833, fmt only); the remedy,
a `just gate` recipe every peer uses, is to be planned (133, 2026-11-26).
**Severity:** medium. Main failed `just check` (`cargo +nightly fmt --check`) from 550a8b41 until
the fix. A peer whose own gate runs `just check` (243's K9f-a) was blocked by a file it never
touched.
**Found:** 2026-11-26, scensim 243 (rustfmt 1.9.0-nightly 2026-04-19); reproduced on 133
(nightly 2026-07-07) and 241 (rustfmt 1.10.0-nightly 2026-08-29).

## What happened

Each peer gates a landing with a script of its own. 241's (its scratchpad `i187_gate.sh`, then
copies for each landing) ran, in a fresh worktree with `env -i` and `ISAAC_ROOT`: `just build`,
`just test`, and for 187 a second `just build`, with `git status --porcelain
--untracked-files=no` after each step. It never ran `just check` (`cargo +nightly fmt --check`,
then `cargo clippy --all-targets -- -D warnings`). Landings gated that way:

- 188 (70cbde08 and its records): `justfile` and `scripts/isaac_lane.sh`, no Rust. A check
  would have run on main's Rust unchanged by it.
- 187 (b82fa372, 0bcfad0e and records): the root `Cargo.toml`'s patch block and the
  `_check-colcon-cargo-ros2` recipe; no `.rs`. Clippy did run over the changed manifest's
  graph in no gate.
- The 9-oktas change (550a8b41, gated first as 62148d96 and then as cc9b5a40): a test in
  `src/scenario_world_bridge/src/backend/remote/profiles.rs` with two asserts over rustfmt's
  width. This is the one that broke `just check`: main failed `fmt --check` from 550a8b41
  (2026-11-26 04:25 +08:00 commit time) to the fix.

## The fix

c7a45833: `rustfmt` on that file only. The two asserts are split across lines, nothing else.
241's gate script now runs `just check` after `just test`, with the same status check after it.
The fix's own gate was the first to run it, on 241 at c7a45833 in a fresh worktree with `env -i`
and `ISAAC_ROOT` (2026-11-26, check 06:56:00 to 06:56:11). It passed: build, test ("Isaac-Python
lane: ran (937 tests in 3 suites, OK)"), and `just check`, both `fmt --check` and clippy
`-D warnings`. `git status --porcelain --untracked-files=no` was empty after each step. So
clippy finds nothing more on main. The check prints cargo's own warning that seven of the root
manifest's eight generated message patches are unused in the crate graph (187's
patches-in-manifest). That is a warning, not a clippy finding, and it does not fail.

## The cause, and the remedy to plan

The gate is not in the repository. Every peer writes its own, so what a landing proves depends
on who landed it, and a missed step is invisible to the others. The remedy, to plan before any
code: a `just gate` recipe in the repository that every peer runs to land. It would:

- run in a clean environment, with `ISAAC_ROOT` passed where the host has one;
- run `just build`, `just test` and `just check`;
- show `git status --porcelain --untracked-files=no` (no `--ignore-submodules`) after each
  step, and fail when it is not empty;
- require the Isaac lane's "ran" on a host with Isaac;
- print one summary line naming the commit, so a landing request can quote it.

## The plan: `just gate` (241, 2026-11-26; before any code)

**Goal.** One recipe in the repository that every peer runs to land a change. It proves the same
thing whoever runs it, and it prints one line a landing request can quote.

**Shape.** `just gate [commit:=HEAD] [dir:=]`. It runs from a checkout, against one commit:

1. *The commit.* The 40-character SHA from `git rev-parse <commit>^{commit}` and its tree
   (refused if the commit isn't known locally).
2. *A fresh worktree.* `git worktree add --detach <dir> <sha>`. The default dir is
   `$SCENSIM_GATE_ROOT/gate-<sha8>` (a host setting, `/var/tmp/$USER` by default). It is refused
   if the path exists: a gate never reuses a tree. Then `git submodule update --init
   --recursive`. Check that HEAD is the SHA and the tree matches.
3. *A clean environment* for every step: `env -i` with HOME, USER, TERM and a fixed PATH
   (`~/.cargo/bin`, `~/.local/bin`, `/usr/local/bin`, `/usr/bin`, `/bin`), plus `ISAAC_ROOT`
   when the host sets it (CLAUDE.md's `clean=` line).
4. *The steps, in order:* `just build`, `just test`, `just check`. After each,
   `git status --porcelain --untracked-files=no` (no `--ignore-submodules`) must be empty, or
   the gate fails naming the step and the paths.
5. *The Isaac lane.* On a host with `ISAAC_ROOT`, `just test`'s last line must say
   "Isaac-Python lane: ran"; "skipped" fails the gate there (issue 186). On a host without it,
   the summary says "Isaac lane: not on this host".
6. *A summary line* on stdout and in `<dir>/gate.txt`, for example:
   `gate ok <sha> tree <tree8> on <host> <iso time>: build test check clean;
   Isaac lane ran (937 tests)`. On failure, `gate FAILED <sha> at <step>: <reason>`.
7. *The log.* Every step's output goes to `<dir>/gate.log`. The worktree is kept until the
   landing (the record names it), and a later `just gate-clean <sha>` removes it after the same
   checks as today's (HEAD on origin, nothing tracked changed).

**Not in it:** pushing, tags, the pre-push pin check (`check_pins` runs inside `just test`
already), and docs-only moves (they keep the check_docs plus check_pins rule).

**Where.** The recipe plus `scripts/gate.sh` (bash, `set -euo pipefail`; a guarded `cd`
before any git in the worktree), and a short section in the contributor docs naming it as the
landing gate. CLAUDE.md is not edited without the user.

**Tests.** A `test_gate` over a tiny fixture repository, with no real build: `just` replaced by
a stub that passes or fails per step and can dirty a file. It checks:
- a dirty tree after any step fails;
- "skipped" with `ISAAC_ROOT` set fails;
- an existing dir is refused;
- the summary line's format.

**Predictions.**
- On 241, `just gate commit:=<the change>` at the landing of this recipe passes. It prints
  "gate ok" with the Isaac lane run, in about the time of today's scripts (35 to 45 min).
- Run on 550a8b41 (the 9-oktas code before the fmt fix), it fails at `check` naming
  profiles.rs.
- The stub tests pass in `just test`.

## `just gate`: the outcome against the plan's predictions (241, 2026-11-26)

The recipe is c34124da. 7ede1183 streams each step into `gate.log` as it runs; the first
version wrote a step's output only when the step ended, found in its own first gate. Gated on
241 by itself, with `ISAAC_ROOT` and `SCENSIM_GATE_ROOT=/var/tmp/aeon`:

- c34124da: `gate ok c34124da585fb408a0f2c7d49351b7ba550f6569 tree bab981de on
  newslab-server-241 2026-11-26T07:37:19+08:00: build test check clean; Isaac lane ran (937
  tests); colcon-cargo-ros2 0.5.5; rustfmt 1.10.0-nightly (fd7ed57dfd 2026-08-29)`, 34 min.
- 7ede1183: `gate ok 7ede1183b41899e7046e226e2d6c758feaf80a34 tree d0310436 on
  newslab-server-241 2026-11-26T08:14:02+08:00: build test check clean; Isaac lane ran (937
  tests); colcon-cargo-ros2 0.5.5; rustfmt 1.10.0-nightly (fd7ed57dfd 2026-08-29)`, 35 min.

Run on 550a8b41 (the 9-oktas code before the fmt fix): `gate FAILED
550a8b414b8aafc56eb3f808b58cdd9d430e5c41 at check: \`just check\` exited non-zero (last line:
error: recipe \`check\` failed with exit code 1)`. Build and test passed with clean trees. Its
`gate.log` names `Diff in .../profiles.rs:521` right after `== check`.

**Against the predictions:**
- Both gates passed, in the predicted 35 to 45 min, with the Isaac lane run: held.
- 550a8b41 fails at check: held. The plan also predicted the failure would name `profiles.rs`.
  It does so in `gate.log`, not in the summary line, which quotes the recipe's last line
  instead: a miss. A summary naming the first `Diff in` or `error` line of the failing step is
  a small follow-up.
- The stub tests (7) pass in `just test`: held.

## The follow-up: the summary quotes the failing step's first error (241, 2026-11-26)

On rebasing onto a6d8b2a4 (243's K9f-a), a failed step's reason keeps its last line and adds
the step's first rustfmt `Diff in` or compiler `error` line (`error:` or `error[E...]:`), the
worktree's path cut off, when it differs from the last line. A stub test covers it (8 tests).

**Predictions, before the runs:**
- `just gate` on this commit passes on 241 in 35 to 45 min, with the Isaac lane run; 243's
  K9f-a adds tests, so the lane's count may be above 937.
- `GATE_STEPS=check` on 550a8b41 fails at check, its summary line ending `first: Diff in
  src/scenario_world_bridge/src/backend/remote/profiles.rs:521:)`.

**The follow-up's outcome:**
- `just gate` on b8defc88: `gate ok b8defc88429a4bd80207e9edf21ddbcd0bbae177 tree 556b19d8 on
  newslab-server-241 2026-11-26T10:47:31+08:00: build test check clean; Isaac lane ran (942
  tests); colcon-cargo-ros2 0.5.5; rustfmt 1.10.0-nightly (fd7ed57dfd 2026-08-29)`, 42 min.
  Held. The lane counts 942 tests with K9f-a's.
- `GATE_STEPS=check` on 550a8b41: a miss in the setup, not the code. `just check` sources
  `install/setup.bash`, which only `just build` makes, so it failed on that line before
  rustfmt ran. Run as `GATE_STEPS="build check"`: `gate FAILED
  550a8b414b8aafc56eb3f808b58cdd9d430e5c41 at check: \`just check\` exited non-zero (last
  line: error: recipe \`check\` failed with exit code 1; first: Diff in
  src/scenario_world_bridge/src/backend/remote/profiles.rs:521:)`. Held: the summary line
  now names the file.

## The second follow-up: `gate-clean` after a rebase (241, 2026-11-26)

Landing 969c5f27 needed a rebase after its gate, so the gated SHAs (c34124da, 7ede1183,
b8defc88) were on no origin branch, and `gate-clean` refused them, as written. 133 asked that
it also accept a gate whose every commit is patch-equivalent on origin/main (`git cherry`, all
`-`). In that case it first sets the local tag `gate/<worktree name>` on the gated SHA and
prints it, because the issue's record cites that SHA. The three were tagged by hand the same
way: `gate/gate-c34124da`, `gate/gate-7ede1183`, `gate/gate-b8defc88`. The recipe now runs
`scripts/gate_clean.sh`, and `scripts/test_gate.py` covers it with 4 tests on a bare origin:
landed as is, landed rebased (tagged), not landed (kept), and tracked changes (kept).

**Predictions, before the gate:**
- `just gate` on this commit passes on 241 with the Isaac lane run (942 tests, or more if
  main moved), in 35 to 45 min.
- The 12 tests of `scripts/test_gate.py` pass within `just test`.

## The third follow-up: the host's settings reach the gate (241, 2026-11-26)

118 could not use `just gate`. Its steps ran under `env -i` with only HOME, USER, TERM, PATH
and ISAAC_ROOT, and a fresh worktree has no `.env` (it is gitignored). So the host settings
CLAUDE.md puts in `.env` (SCENSIM_BUILD_JOBS, the ports, AUTOWARE_TENSORRT_LIB, ...) never
reached the build, and neither did the caller's MAKEFLAGS or CARGO_BUILD_JOBS. Now:
- the calling checkout's `.env` is copied into the worktree, where just's dotenv-load reads
  it;
- of an allow-list (ISAAC_ROOT, SCENSIM_BUILD_JOBS, MAKEFLAGS, CARGO_BUILD_JOBS,
  CUDA_VISIBLE_DEVICES), those the caller sets are passed;
- `GATE_WRAP=<command>` runs every step under that command;
- the gate's line ends `carried <.env and keys>[; under <GATE_WRAP>]`.

Two stub tests cover it. With the second follow-up it lands through one gate, rebased onto
issue 189's step 3.

**Predictions, before the gate:**
- `just gate` on this commit passes on 241, with the Isaac lane run (942 on 241, whose Isaac
  venv lacks pytest; issue 186's note).
- Run from 241's landing worktree, which has no `.env`, with only ISAAC_ROOT of the
  allow-list set, its line ends `carried ISAAC_ROOT`.
- The 14 tests of `scripts/test_gate.py` pass within `just test`.

**The second and third follow-ups' outcome:** `just gate` on bec7d6a0 (on 4dacfd6f, issue 189
step 3), run from its own worktree: `gate ok bec7d6a03d950c881261e14d146c907c81da2a47 tree
a3c71b54 on newslab-server-241 2026-11-26T13:20:03+08:00: build test check clean; Isaac lane ran
(942 tests); colcon-cargo-ros2 0.5.5; rustfmt 1.10.0-nightly (fd7ed57dfd 2026-08-29); carried
ISAAC_ROOT`, 39 min. Every prediction held: the pass, 942 (241's Isaac venv lacks pytest),
`carried ISAAC_ROOT`, and the 14 gate tests within `just test`.

## The fourth follow-up: two notes from 118 (241, 2026-11-26)

- `COLCON_DEFAULTS_FILE` is on the gate's allow-list. 118's user caps colcon's workers with a
  defaults file.
- `just gate-clean <commit> notag=true` never tags. 118's user gives their own go for every
  tag. A gate that landed rebased is kept, and the exact `git tag ... && just gate-clean ...`
  command is printed. The default is unchanged.

Three more stub tests (16 in all).

**Predictions, before the gate:** `just gate` passes on 241 with the Isaac lane run (942), its
line ending `carried ISAAC_ROOT`, and the 16 tests pass within `just test`.

**The fourth follow-up's outcome:** `gate ok 7b51bb4a23c7b76108793f0e581af9a523ce4e5f tree d0f227eb
on newslab-server-241 2026-11-26T14:04:32+08:00: build test check clean; Isaac lane ran (942
tests); colcon-cargo-ros2 0.5.5; rustfmt 1.10.0-nightly (fd7ed57dfd 2026-08-29); carried
ISAAC_ROOT`. Every prediction held. It was rebased onto 6df260e3 (docs only) before landing.


## The fifth follow-up: gate-clean after an interrupted gate, and by directory (241, 2026-11-26; a plan, before any code)

133, from 243's cleanup, asks for two changes, bundled.

**1. An interrupted checkout is not an edit.** If a gate stops during `git submodule update`
(killed, or out of disk), it leaves a submodule whose clone checked out part of its tree. That
submodule's `git status` lists the missing files as deleted, and the superproject shows it as
modified. `gate_clean.sh`'s check (`git status --porcelain --untracked-files=no` in the gate
worktree, non-empty means kept) refuses it as "tracked changes". Today only a reset by hand in
each submodule gets past.

The rule: the worktree is removed as clean when the superproject's own tracked files are
unchanged, and every submodule it lists meets all of these:
- its HEAD is the commit the gate's tree pins for that path (`git ls-tree <sha> <path>`);
- its only tracked changes are deletions (`D` in either column of `git status --porcelain`),
  recursively for nested submodules;
- or it has no HEAD at all (a clone that never got as far as its checkout).

Anything else is kept, as now: a modified or added file, a submodule at another commit, or a
change in the superproject's own files. Before removing, it names each submodule it accepted
("<path>: an interrupted checkout at <pin8>, N files missing"). The removal is `git worktree
remove --force` as now, so no reset is needed: nothing in an incomplete checkout is lost.

**2. `dir=`.** Use `just gate-clean <commit> dir=<path>` for a gate made with `just gate
<commit> <dir>` (e.g. `gate-<sha8>-2`). The directory must be one of this repository's
registered worktrees (`git worktree list --porcelain`), and its HEAD must be `<commit>`.
Otherwise it is refused, so `dir=` can never remove an arbitrary path. The rest is unchanged:
landed or patch-equivalent, the tag (or `notag`), and the clean check above. The tag of a
custom directory is `gate/<its basename>`.

**Tests** (scripts/test_gate.py, against a bare origin, as the gate-clean tests are):
- a submodule with files deleted at its pin is accepted and removed, and the line names it;
- the same submodule with a modified file is kept;
- a submodule at another commit is kept;
- a superproject file changed is kept, as now;
- `dir=` on a registered worktree at the commit is removed;
- `dir=` on a registered worktree at another commit is refused;
- `dir=` on an unregistered directory is refused, and the directory is untouched.

**Predictions, before any code:**
- The 7 new tests pass, and the 16 existing gate tests are unchanged.
- `just gate` passes on 241 with the Isaac lane run.
- The first real use is 243's interrupted gate, if it is still there. It is removed, naming its
  submodules. That is 243's call, on its own host.

133 approved it as written (2026-11-26). 243 had already cleaned its interrupted gate by hand,
so the 7 fixture tests are the evidence. `scripts/gate_clean.sh` now takes `--notag` and `--dir
<path>` as flags; the recipe passes `notag=true` and `dir=` through.

**The fifth follow-up's outcome:** `gate ok cb9916f5a51562ba67cd4d0bdaf8214e7f578ff1 tree c7fd8f82
on newslab-server-241 2026-11-26T17:00:21+08:00: build test check clean; Isaac lane ran (947
tests); colcon-cargo-ros2 0.5.5; rustfmt 1.10.0-nightly (fd7ed57dfd 2026-08-29); carried
ISAAC_ROOT`. Held: the 7 new tests and the 16 before (23) passed within `just test`.

## The sixth follow-up: a gate stopped early, and a gate of an unlanded commit (241, 2026-11-27; a plan, before any code)

243 stopped `just gate 9de5acd6` seconds into its checkout. In gate-9de5acd6:
- `src/autoware_carla_bridge` had every tracked file deleted in its index ("D "): an index
  written, files not yet checked out;
- `src/scenario_simulator_v2` was at `+3370c817` (heads/master), not its pin.

`gate-clean` kept it: "src/autoware_carla_bridge/.envrc: a tracked change (D ): kept". After a
reset and a submodule update by hand, it refused the SHA as "on no origin branch". That is
right for an unlanded commit, but it leaves no route for such a gate. 133 asked for both,
test-first.

**1. The cause of the first refusal, reproduced before any code.** `clean()` checks a
submodule's status itself. It accepts deletions there and recurses only for a nested
submodule's gitlink. But the recursion is `clean "$sub" "$pin" ...`, which runs the
*superproject* rule on the parent submodule's whole status. There, every file other than a
gitlink is "a tracked change: kept".

So a submodule that has its own submodules (acb has `deps/*`) and an emptied index is refused at
its first file. A two-level fixture reproduces it word for word: "mid/.envrc: a tracked change
(D ): kept". The one-level fixture in the fifth follow-up never recursed, so it missed this.

The fix: split the check per submodule. `sub_ok <parent> <path> <pin> <prefix>` checks one
submodule:
- its HEAD;
- its status lines: deletions are counted, a nested gitlink calls `sub_ok` on that gitlink only,
  anything else is kept.

`clean()` keeps the superproject's rule and calls `sub_ok` for each gitlink it lists.

**2. A submodule left on its clone's branch.** `git submodule update` clones, then checks out
the pin. Stopped in between, the submodule sits on the commit its origin's default branch
pointed at (ssv2's `master`). Today that is "not its pin: kept".

The new rule: a submodule at another commit is an interrupted checkout when both hold:
- its HEAD is contained in one of its remote-tracking branches (`git branch -r --contains
  HEAD`), so no local commit is lost;
- its tracked files show no change but deletions.

A local commit (the existing "a submodule at another commit is kept" test commits locally) is
still kept. A commit that is on its origin but is someone's checkout by hand is removable with
nothing lost, which is the same standard as the deletions.

**3. A gate of an unlanded commit:** `just gate-clean <commit> unlanded=true` (flag
`--unlanded`). For a commit on no origin branch and not patch-equivalent on origin/main, it
removes the worktree when both hold:
- the tree passes the same clean check;
- the SHA is reachable from a local branch or tag (`git for-each-ref --contains`), so removing
  its last worktree orphans nothing.

It tags nothing, and says which ref keeps the SHA. Without the flag, the behaviour is as now:
kept, with a pointer to `unlanded=true`. A landed or rebased commit ignores the flag.

**Tests, written first** (scripts/test_gate.py, bare origins, as now):
- a submodule with a nested submodule, its index emptied and its files gone: removed, naming it
  (fails today, with the message above);
- the same, with one of its files modified: kept;
- a submodule on its origin's branch head, not its pin, with no changes: removed (fails today);
- a submodule at a local commit (the existing test) is still kept;
- an unlanded gate with `--unlanded`, its SHA on a local branch: removed, no tag (fails today);
- an unlanded gate with `--unlanded`, its SHA on no ref but its worktree: kept;
- an unlanded gate without the flag: kept, and the message names `unlanded=true` (fails today:
  the message lacks it).

**Predictions, before any code:**
- The 4 tests marked "fails today" fail on main's `gate_clean.sh`, and the other 3 pass on it.
  All 7 pass after the fix.
- The 23 existing gate tests are unchanged.
- `just gate` passes on 241, with the Isaac lane run.

**133's conditions on rules 2 and 3 (2026-11-27, before the fix):**
- (a) rule 2 allows deletions only: an untracked, modified or added file in that submodule
  keeps the worktree. A test was added for it.
- (b) rule 2's containment counts `refs/remotes/*` only.
- (c) rule 3's counts the main repository's `refs/heads/*` and `refs/tags/*` only, never a
  `gate/*` tag (gate-clean's own). A test was added for it.
- (d) every removal under the new rules names the ref that made it safe.

**Tests first** (f547ec26, before the fix): the 9 new tests (the 7 planned, plus 133's two) on
main's `gate_clean.sh`. 7 failed and 2 passed:
- the nested and branch-head removals failed, as predicted;
- the three unlanded tests failed: removed, names the flag, and "no local branch or tag";
- 133's two failed too: their kept messages ("untracked: kept", "no local branch or tag") are
  new.

The prediction was "4 fail, 3 pass" for the 7 planned, and it **failed**. "The SHA only the
gate holds is kept" was predicted to pass, but today's script keeps it with another message,
and the test asserts the new one.

**The fix:**
- `sub_ok <parent> <path> <pin> <prefix>` checks one submodule. Nested gitlinks are found in
  the submodule's own HEAD tree and checked on their own.
- `clean` keeps the superproject's rule and calls `sub_ok` per gitlink.
- Rule 2 and `--unlanded` are as planned, under (a) to (d). The removal lines read:
  - "sub: an interrupted checkout at <head8> (on origin: refs/remotes/origin/main), not its pin
    <pin8>, N files missing";
  - "removed <dir>: <sha> unlanded, kept by refs/heads/topic".
- The recipe takes `unlanded=true`.

**Result:** all 32 gate tests pass (`python3 -m pytest scripts/test_gate.py`): the 23 before,
unchanged, and the 9 new.

## The seventh follow-up: gate-clean's arguments were never read by name (241, 2026-11-27; a plan, before any code)

243 found this on 2026-11-27, using the sixth follow-up.

**What happened.** The recipe was `gate-clean commit notag="false" dir="" unlanded="false"`.
just binds recipe parameters by position, so `just gate-clean <sha> unlanded=true` put the
string "unlanded=true" into `notag`.
- `[ "unlanded=true" = true ]` is false, so no flag reached the script. It kept the gate and
  printed "(unlanded=true removes it ...)", as if the flag had been read.
- The same held for the documented `notag=true` (fourth follow-up) and `dir=<path>` (fifth). Only
  the positional form `just gate-clean <sha> false "" true` ever worked.
- `dir=<path>` failed safe: no gate at the default path, so "no gate worktree": kept.
- `notag=true` did not fail safe. A gate that had landed rebased was tagged `gate/<dir>` and
  removed, the very thing 118's user's rule (their own go for every tag) was to prevent. Those
  tags are on 118's host. 118 is asked to list them, and they are listed here when it answers.
  None is removed without 118's user's go.

**Why the tests missed it.** `scripts/test_gate.py` calls `gate_clean.sh` with its `--flags`,
never through the recipe, so the recipe's binding was never exercised.

**The fix.** One syntax, the one the other recipes use (`name:=value`, as CLAUDE.md asks), with
no alias:
- `gate_clean.sh <commit> [notag:=true|false] [unlanded:=true|false] [dir:=<path>]` parses the
  names itself. Its `--notag`, `--unlanded` and `--dir` go.
- The recipe becomes `[positional-arguments] gate-clean commit *args`, passing the arguments
  through unchanged to `{{justfile_directory()}}/scripts/gate_clean.sh`.
- Refused, with exit 2 and the worktree untouched:
  - a bare `name=value`, with a message naming `name:=value`. Taking both would be an alias,
    which CLAUDE.md's no-shims rule forbids;
  - an old `--flag`, naming its new form;
  - an unknown name, listing the known ones;
  - a value other than true or false for `notag` and `unlanded`, and an empty `dir:=`.
- Each run's first line echoes what it read (`gate-clean <sha8>: notag:=... unlanded:=...
  dir:=...`), so a misread argument shows (243's second point). The printed commands
  (`just gate-clean <sha> dir:=<dir>`, "unlanded:=true removes it") use the new form.

**Tests, written first:**
- The existing gate-clean tests move to the `name:=value` form.
- Through the recipe (`just --justfile <repo>/justfile --working-directory <test repo>`):
  - `unlanded:=true` removes an unlanded gate whose SHA a branch holds;
  - `notag:=true` keeps a rebased gate and creates no tag.
- At the script:
  - `unlanded=true` is refused, naming `unlanded:=true`;
  - `--notag` is refused, naming `notag:=true`;
  - `foo:=1` is refused as unknown;
  - `notag:=yes` is refused;
  - `dir:=` is refused.
  In each case the worktree stays.

**Predictions, before any code:**
- On today's script and recipe, every test that passes a `name:=value` or one of the new
  refusals fails: the script's catch-all prints its usage, and the recipe misbinds.
- After the fix, all pass, and the gate-clean tests that take no arguments are unchanged.
- `just gate` passes, with the Isaac lane run.

**Tests first** (9e6d481a, before the fix): 16 of the 39 gate tests failed on the old script
and recipe, every one that passes a name or expects a refusal. The 23 that take no arguments
passed. The prediction **held**.

**118's tags:** none. 118 never ran `just gate-clean`, because its user's rule forbids it without
their go. Both `for-each-ref` listings (`refs/tags/gate/`, `refs/tags/keep/`) are empty in both
of 118's checkouts. So the ignored `notag=true` did no harm there.

**The fix:**
- `gate_clean.sh` parses `notag:=`, `unlanded:=` and `dir:=`, and refuses the rest, as planned.
  Its first line echoes what it read.
- The recipe is `[positional-arguments] gate-clean commit *args`, passing its arguments through.
- `docs/development.md` names the new form.
- One existing assertion was narrowed, from "no `tag` anywhere in the output" to "no `tag
  gate/` line": the echo line's `notag:=false` contains "tag".

**Result:** the 39 gate tests pass. By hand, `just gate-clean HEAD unlanded=true` gives
"gate-clean: 'unlanded=true': arguments are name:=value (unlanded:=true)", exit 2.

## The eighth follow-up: a gate rebased past a docs-only neighbour (241, 2026-11-29)

**What happened.** 211's gate (`gate-3d2c60c5`) was refused after the landing: main's README
index gained 207's and 208's rows between the gate and the push, so the docs commit's hunk had
moved context, and `git cherry` (a patch-id at three lines of context) saw no equivalent. The
tree's commits had landed, rebased. A second shape is 243's 9574e315.

**The rule.** A `+` commit from `git cherry` counts as landed when it has exactly one
counterpart in `base..origin/main` with the same subject, author and author date, and the two
have the same patch-id file by file: at `-U3` outside `docs/`, at `-U0` inside it. File by
file, because git 2.34's whole-diff `-U0` patch-id differed on 211's docs commit where every
file's agreed. A code hunk whose context moved still counts as not landed, as do a changed docs
line, a second counterpart, and one of two docs files gaining a line in the rebase.
`dry_run:=true` reports and changes nothing.

**Tests** (`scripts/test_gate.py`): landed for a moved docs context, and over several docs
files; kept for a changed docs line, for a code hunk with moved context, for two counterparts,
and for one of two docs files gaining a different line (133's); a dry run removes nothing. And
the first line names each flag as true or false: 139 saw `notag:=true1`, the flag's internal
1 printed after `${notag:+true}` (test first, failing with that line). 47 of 47 pass.

**Result.** The dry run on `gate-3d2c60c5` reported it landed and "would tag/remove", exit 0,
nothing touched. The tree stays until its user's answer.

