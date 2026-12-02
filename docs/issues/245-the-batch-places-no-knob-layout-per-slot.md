# 245: the batch places no knob layout per slot

**Status:** fixed in code and tests (118, 2026-12-02; design approved by 133 the same day,
built as designed below); cs3_layout's 18 survey runs rejoined, scored against the prediction
(NAS 092-replay-survey/118/: prediction-245.md, score-245.md): 2 of 3 hit. **Severity:** low. cs3_layout (k9_cs3,
18 runs in 092's replay survey) binds `scensim.knob.works`, a prop layout (092 K9f-b: the works
on west_street, `layouts/Town01/west_street_closed`), and the batch's compiler refuses it as
"the world supports this knob per slot". **Found:** 2026-12-02, diagnosing issue 244.

Unlike issue 244's bindings, a layout is the world's: its barriers are objects every entity
meets, so it cannot be played back with the ego. The batch would need the knob's layout read
and its props instanced per slot, as `zone_layout` already is (subset.WORLD_KNOBS). Until then
cs3_layout stays out of the replay survey.

## Design (118, 2026-12-02; proposed, not built)

**What seats does.** `scensim run` resolves each bound knob whose testbench value names a
layout (`layouts.bound`; k9_cs3's `works: {closed: {layout: west_street_closed}}`), places its
props on the map's anchors (`layouts.place`: lanelet and lanelet-local s, or a world point,
plus heading) and writes the run's own copy of the scenario (`layouts.inject`): each prop a
`MiscObject` ScenarioObject and an Init `TeleportAction`. SSv2 then treats the three barriers
as ordinary entities: its collision condition, the truth and `box_gap` see them. CARLA spawns
`static.prop.streetbarrier` as a physical prop (mass 50), but nothing in cs3's verdict reads
that physics: contact is box overlap.

**What the batch already has.** The compiler takes `MiscObject` entities as role `prop`
(compile.py `_kind`, role assignment): kinematic, at their Init pose per slot, inside
`storyboard.overlap` (so in the contact lines of `truth.py` and the score's `contact`) and
among the default vehicles' front entities (`core.py`, the `others` set). A per-slot presence
mask exists too (`Compiled.present0`, issue 092 section 13): an absent entity is not stepped,
not anyone's front entity, in no collision, and its frames are NaN. So the batch does not need
a new kind of object; it needs the layout's props in the compiled entity list, present only in
the slots whose knob value adds them.

**Proposal.**

1. *Classify by the testbench, not by knob name.* `subset.check` gets the testbench's
   `world_knobs` (optional; without it, today's refusal stands). A knob whose every value is
   `null` or `{layout: <name>}` is BATCH, "a prop layout, as MiscObject props per slot";
   one with any other value (a profile, a zone set the batch lacks) keeps its current class.
   `works` is then batchable by what it is, and a future `cones` knob needs no entry in
   `WORLD_KNOBS`.
2. *Reuse seats' placement, unchanged.* The compiler calls `layouts.for_run` once per distinct
   knob value among the records (cs3: `none` and `closed`), with the project's anchors, so the
   batch's barriers stand where seats' did to the bit (the same `place`, the same lanelet and
   s). A layout on a distribution is refused there already, by name.
3. *What the compiler emits.* The union of every distinct value's props, appended to the
   entity list as role `prop` (name, `box` as length/width/height and centre, `h`), their
   pose from the placement (a lane anchor through `world.lane_pose`, the same way the compiler
   resolves an Init LanePosition; a point as is), and `present0[k, prop]` true
   exactly in the slots whose bound value's layout holds that prop. Two layouts naming one prop
   are refused as on seats ("two writers"). No new xosc is written: the batch compiles the
   source and the placements, and the result records, per slot, each layout's name and
   `sha256` (as resolved.yaml's `copy.layouts` does on seats), so agreement compares a slot
   with the seats run that used the same layout bytes.
4. *Isaac Lab: no physical props in this step.* Engine A's PhysX cars collide across envs
   (layout.py: no per-env collision group), and a prop is only a box the verdict reads, so the
   props stay kinematic tensors and are not spawned as Isaac Lab assets. Contact is the box
   overlap both engines and SSv2 already agree on. With the ego played back from truth
   (issue 244, the only way cs3_layout runs, since its pilot map is an ego input) the ego's
   motion is seats' own, so the barrier's physics on the ego is already in the recording.
   A batched *policy* ego that must feel a barrier (be stopped by it, push it) needs a
   per-env rigid body: then each prop becomes one Isaac Lab `RigidObject` per env at
   `env_origin + pose`, kinematic (`kinematic_enabled`), inside its slot's route box so no
   other slot's car reaches it; that is refused by name until a policy needs it ("a prop
   layout with physical contact: run it on seats"), as engine B's road is today.
5. *A camera or lidar policy* would also need the props rendered per slot; the same refusal
   covers it (a sensor-fed policy is CONDITIONAL already).

**Tests (red first).** cs3_layout's records with `closure` = `none` in slot 0 and `closed` in
slot 1: slot 1 holds three props at seats' placements (x, y, yaw to 1e-9 against
`layouts.place`), slot 0 none present; an ego driven through s 20 of west_street overlaps in
slot 1 only; a layout prop in two bound layouts is refused by name; `subset.check` without the
testbench still refuses `works`. Then cs3_layout's 18 survey runs go back into 092's replay
survey under `--ego-from-truth`.

**Size.** One function in subset (the classification), one in compile (placements into
entities and `present0`), no Isaac code. scensim_batch gains a dependency on
`scensim.layouts` and `scensim.anchors`, as it already has on `scensim.behaviour`.

## Built (118, 2026-12-02)

As designed, red first (`test_subset_layout_knob.py`, `test_layout_props.py`: 12 failing on the
missing arguments). `subset.is_layout_knob` and `check(..., world_knobs=)` classify the knob;
under a batched policy it is refused by name (`LAYOUT_KNOB_POLICY`: no physical contact,
nothing a sensor sees). `compile_scenario(..., project=)` reads the testbench's knobs, calls
`layouts.for_run` once per distinct bound value, adds the props in memory with
`layouts.add` (split out of `inject`, so seats and the batch write a prop the same way;
`inject`'s bytes are unchanged), sets `present0` for the slots that bind none, and records
`Compiled.layouts`. One case the design did not name: the survey replays a seats run's own copy
(`scenario.xosc`), which already holds the props. A prop the scenario holds exactly as
`layouts.add` writes it (entity and Init teleport) is that copy's and is compiled as it is,
present in every slot, so a slot whose value adds none is refused ("compile the source");
anything else of the same name is two writers. `agreement_run.py --project <testbench>` passes
the testbench, and the row gains `layouts`.

## The survey's cs3_layout jobs (118, 2026-12-02)

Predicted before the run (NAS 092-replay-survey/118/prediction-245.md, sha256 3f03ba61), run on
the 9 seats runs behind the survey's 18 cs3_layout jobs (243's NAS copy, k9f-runs/) with
`--project`, scored as written (score-245.md, rows-245/, SHA256SUMS-245):

| Prediction | Predicted | Got | |
|---|---|---|---|
| Compile, played_back, layouts per job | 18 of 18 | 18 of 18 | hit |
| Outcome agrees where seats passed or failed | 16 of 16 | 16 of 16 | hit |
| The 2 seats-error jobs disagree | false in both | true in both | miss |

The miss is the prediction's: copied from issue 244's, scored before issue 239, whose rule
compares the seats storyboard with the batch's rather than the seats run's verdict. Both error
runs are a harness error (the illumination profile's read-back) over a storyboard that passed
on both sides, so they agree. The 10 run copies compiled as they are; the anchor drift the
prediction named as a risk did not occur (the lock pins the runs' dataset).
