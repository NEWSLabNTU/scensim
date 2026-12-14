# PRs, a merge queue, and issues on GitHub

Status: approved by the user 2026-12-03. Replaces the central code slot (133 hands out
turns; each landing re-gates every other change) and the in-repo issue and roadmap status files.

## Why

A landing today costs a 60-minute local `just gate`, and every code landing forces each other
gated change to rebase and gate again, so the team waits on one queue that a person runs.
Issue numbers come from one session for the same reason. The user wants agents to open PRs that
merge themselves when checks pass, quality kept by those checks, with the time spent in
workflows measured.

## Decisions taken (the user, 2026-12-03)

- GitHub-hosted runners only, no self-hosted runners for now.
- Component pins keep exact equality for now; a chain lands component PRs first, then one
  superproject pin PR. A single source of pins may come later.
- Issues and work phases live on GitHub, not in `docs/issues/` and `docs/roadmap/` status.

## The flow

1. An agent branches from `main` and opens a **draft PR** naming its issue (`part of #N`, or
   `closes #N` only when the merge completes it).
2. Before marking it ready, the agent runs `just gate` on its own lab host (CARLA and Isaac
   lanes included; CPU-only, the CUDA tests run with `just gpu-test`, issue 269) and pastes
   the `gate ok <sha> tree <tree8> ...` line into the PR body.
3. **Marking ready is the trust signal.** A workflow (`automerge.yml`) then puts the PR in the
   **merge queue** once its `CI` has passed: when CI completes on the PR's current head (CI runs
   again when a PR is marked ready or reopened). It acts with a GitHub App token: actions taken with the
   default token start no workflows. Not an auto-merge arm: under a required queue an armed,
   green PR stayed out of it, and the queue refuses a PR whose `CI` has not passed (#72).
   By hand: the GraphQL mutation `enqueuePullRequest` on a green PR enqueues it (`gh api graphql
   -f query='mutation($id:ID!){enqueuePullRequest(input:{pullRequestId:$id}){mergeQueueEntry{position}}}'
   -f id=$(gh pr view <n> --json id -q .id)`); `gh pr merge --rebase` does not enqueue here, and
   never `--auto`.
   Until the App exists (the org variable `SCENSIM_APP_ID` empty) the workflow only says it is
   disabled and passes (#126); enqueue by hand.
4. The queue tests batches of up to 4 PRs on top of `main` and merges a green batch by rebase,
   so history stays linear. A red PR is ejected and the rest retried.
5. Rebasing an open PR re-runs only the cheap lane; the heavy lane runs once per batch.
6. **After fixing a ready PR's gate line, rerun the failed run**: `gh run rerun <id> --failed`.
   Editing the body starts a new run, but GitHub counts every run's `CI` on the head, and the
   older red one blocks the merge until it is rerun (fail-closed, #119). A PR's runs are never
   cancelled in progress: a newer one queues behind the running one, and a pending one that a
   newer one replaces leaves no check.

No slot, no central re-gate. Drafts never enter the queue, so a change waiting for a decision
stays a draft (label `S-needs-ruling`). The label does not take a queued PR out: dequeue it by
hand. Taken off a green PR, it queues the PR at its next CI run. The workflow has no
`pull_request_target` trigger, which GitHub's policy for this public repository refuses (#153).

## One required check, `CI`

One aggregator job named `CI`, never path-filtered (a check that never reports blocks forever);
what it runs depends on the event.

| Lane | Event | Runs | Target |
|---|---|---|---|
| PR | `pull_request` | check_docs, check_pins (pins move forward only), the static lane rules, ruff, rustfmt, clippy, Python unit tests that need no Autoware, CARLA or Isaac; the **gate attestation**: the PR body's `gate ok` line attests this PR's change (below) | ≤ 10 min |
| Queue | `merge_group` | `colcon build`, `just test` without the Isaac lane, `just check` | ≤ 45 min a batch |
| Nightly / dispatch | `schedule`, `workflow_dispatch` | the cheap and queue lanes on `main`, flake counts | not required |

**Gate-only tests.** A few tests run in the local gate and are skipped on GitHub's lanes
(`GITHUB_ACTIONS`), each with a reason string that starts "gate-only:", because they would
take the lanes past their time limit. The Isaac-Python lane is one of them. The others are the
FollowTrajectoryAction torch engine's two subprocess tests (#284):
`test_no_host_reads.InASubprocess`, the lazy runs of the sync-free engine under the host-read
guard (ft_straight, and k23 on Town01's lanelets), and `test_follow_trajectory_torch`'s
`test_bit_for_bit_on_glibcs_math`, the comparison against the scalar port on libm; and the
lanelet distance's large bit-for-bit draw, `test_lanelet_distance_torch`'s
`test_a_large_draw` (092 K2.3 part b). Each costs minutes on a hosted runner. The torch engine's executor
cases and the lanelet distance's small draw stay in CI.

Jobs run in `container:` on one image, `ghcr.io/newslabntu/scensim-ci:<tag>` (Ubuntu 22.04,
ROS 2 Humble, the Autoware 1.5 packages our build and tests need, Rust and the colcon plugins),
rebuilt on a schedule and when a dependency moves. Build caching: sccache with the Actions cache
backend (a hosted runner's path is the same every job, so cache keys hit).

**The gate attestation** (133, 2026-12-03; `scripts/check_gate_attestation.py`) attests the
PR's own change, not a tree. The change is the PR's diff from its merge-base with the base
branch, documentation left out, as `git patch-id --stable`; the gated commit's (`gate ok <sha>`,
against its own merge-base) must equal the PR head's. Documentation is the queue lane's rule,
`scripts/ci_docs_only.py` (#210): a `.md` file under `docs/` or at the top level, or an issue
or PR template, that no test reads. A rebase that applies cleanly keeps the change, so the
attestation carries over; a rebase that resolved a conflict in code changes it, and the PR
needs a re-gate. A PR that changes only documentation needs no line and passes saying so; a
document a test reads counts as code, as in the queue lane. The line's driver (`driver <sha8>`, issue #109) must be the gated commit, without
`+edited`. A gate run from a stale or edited checkout's gate.sh does not attest (#116). A gated
commit branched before #109, whose own gate.sh writes no driver field, needs none. A line that
has one must still name the gated commit. Integration with the new `main` is the queue lane's job.

CARLA scenarios, Isaac Sim and anything on a GPU stay out of `CI`: they are covered by the local
gate before ready and by lab runs, whose results go in the PR or its issue.

Docs-only PRs take the same path; their queue lane finds nothing to build and passes in minutes.

## Component repositories

Each component gets the same `CI` (its own cheap lane; its queue lane builds and tests it at its
`deps/` pins) and the same auto-merge. A change across repos lands as a chain: the component PRs
merge first, then one superproject PR moves the pins and every component's `deps/` pins
together; `check_pins` stays exact. The pre-push pin hook stays and is also in `CI`.

## Issues on GitHub

Labels, four families, open/closed being the status:
- `A-` area: A-bridge, A-carla, A-isaac, A-acb, A-aib, A-ecu, A-spec, A-protocol, A-batch,
  A-sampler, A-launch, A-agent, A-ci, A-docs, A-testing;
- `C-` kind: C-bug, C-limitation, C-tech-debt, C-feature, C-test-gap, C-measurement, C-tracking;
- `S-` hold: S-needs-ruling (waits for the user), S-blocked, S-parked, S-held;
- `P-` priority: P-high, P-medium, P-low.

Body: the defect, how it was seen, expected behaviour, acceptance. Diagnoses, measurements,
predictions and scored results go in **comments, one per finding or event**, never progress
chatter. Predictions fixed before a run are a comment posted before the run, with the NAS file
and its sha256; the scoring is a later comment. A design decision moves to `docs/design/` and the
issue links it. Ownership is the assignee.

## Phases on GitHub

One `C-tracking` issue per active phase: a checklist, one box per work item, each linked to its
issue or PR. That issue is the only live status. The phase's doc in `docs/roadmap/` stays as the
design record (rationale, measurements, decisions) without a status line, and names its tracking
issue. No milestones or Projects fields for now.

## Migration

- GitHub numbers start at 2 here (only PR #1 exists), so they would collide with the 262 doc
  issue numbers. From the cutover, `#N` always means GitHub; an old doc issue is written
  `doc-NNN` (e.g. `doc-241`).
- Open doc issues (about 38) and active phases are recreated on GitHub, each linking its file;
  the files stay read-only as history, with a pointer line to the new issue. Closed ones stay
  files only.
- A dry-run planner lists every issue and label it would create; the user reviews the count
  before anything is created (each creation notifies watchers).
- 133 stops handing out numbers at the cutover, not before.

## API quota and agents

One account's 5000 requests an hour are shared by every agent. A scheduled workflow mirrors
issues to a git branch as JSON lines; agents read that with `git fetch`. Only assignments,
labels and comments write. No polling loops. Agents check an issue is still open on GitHub
before taking it.

## Time budget, tracked from day one

PR open to merge (p50, p90); local time to ready; PR-lane and queue-lane minutes; hosted
minutes a month; queue ejections; flakes a week (a flaky test is quarantined, with an issue).
A nightly job writes them to the mirror branch.

## What the user sets up once

- Enable auto-merge on each repository; a ruleset on `main`: require `CI`, require the merge
  queue (rebase, batches up to 4), block force-pushes.
- Create a GitHub App with contents, pull requests, issues and checks write; install it on the
  nine repositories; its key as an Actions secret.
- Allow GHCR packages for the organization.

## Rollout

1. The CI image and the PR lane, not required; measure its time. Risks first: whether the
   Autoware part fits a hosted runner's disk (about 14 GB free) and whether carla-rust builds
   without a local CARLA.
2. The queue lane on `merge_group`, measured on a test PR.
3. The user's setup; `CI` required; `automerge.yml`. The old slot ends.
4. Labels, the mirror, the dry-run planner, the user's review, then the issue and phase cutover.
5. Components, one at a time, once the superproject runs clean for a week.

## What stays

Linear history, no force-push; behaviour changes and design decisions go to the user before
code; predictions before runs; the GPU rule; issue doc files as history.
