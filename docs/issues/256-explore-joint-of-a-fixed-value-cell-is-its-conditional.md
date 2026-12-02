# 256: an explore cell fixed by its scenario reports its conditional as a joint

**Status:** fixed in code and tests (118, 2026-12-03; red ccecb93f). **Severity:** medium: a report that reads
as a rate under one base, and is not. **Found:** 2026-12-02, by 241, writing the predictions for
testing framework step 8 task 6 on `cs1_walker_search` (illumination x surface).

## What happens

Step 8's explore (`scensim_sampler.explore`) runs one K11 search per cell; each cell is its own
scenario, which fixes the cell's attributes (`scensim.cell.<attr>` properties, or a parameter
the cell's knobs set to one value). `init` records each cell's mass with K7's
`sampler.cell_mass(cell)`, and `report` writes each cell's `joint` as its fresh-stage
conditional times that mass.

K7's `cellmass` gives an attribute that its scenario fixes mass 1 (cellmass.py, "a fixed value
(mass 1)"): within that scenario, every record is in the cell. That is right for K7, whose
records come from one scenario, and wrong here: the explore's cells come from different
scenarios, each fixing its own value, so a fixed-value cell's mass 1 is a probability under its
own base, not its share of a common one. Its `joint` then equals its `conditional`, and the four
cells of illumination x surface carry joints that sum to about four times the rate. They are not
a partition of anything, and a reader who adds them, or takes their sum as the explore's
headline, overstates the failure rate by the number of cells.

`report` already refuses a pooled rate (`pooled=True`, section 2.5); it does not stop the
joint per cell from being read as one, and offers nothing for a summed joint at all.

## The rule

The user's (testing-framework.md section 7, item 4; table row C5): no cross-category headline
until exposure statistics are supplied. A fixed-value cell is a category of its own here: its
share of the population is an exposure statistic, which only the user can supply.

## The fix (133, 2026-12-03)

1. `report` gives a fixed-value cell (any cell attribute its scenario fixes) its `conditional`
   and no `joint` unless the explore spec declares that cell's exposure weight; the cell names
   why (`joint_why`: the attributes its scenario fixes, and the missing weight).
2. An explore spec may declare `exposure: {<cell index>: <weight>}`, weights in (0, 1] summing to
   at most 1: the cell's share of the population, the user's statistic. A fixed-value cell with
   a weight gets a joint of its conditional times its weight times the mass of its drawn
   attributes (K7's mass, in which the fixed ones count 1).
3. `report(out, summed=True)` gives the summed joint over the cells (P(failure) over the
   declared mixture) only when every cell has a joint; otherwise it is refused, naming each cell
   without one and why (the missing weight, or no conditional yet). The summed joint has no
   interval: the cells' intervals are not joint.
4. A cell whose attributes are all drawn under one base (none fixed) keeps its joint as today:
   its mass is a share of that base.

Red first: a test of the four-cell explore whose cells each fix their surface, asserting no
joint without weights, the refusal of a summed joint naming the cells and the missing weights,
and the joints and their sum with declared weights.

## Built (118, 2026-12-03)

`cellmass.fixed_attributes(sampler)` names the attributes K7's mass counts as 1 by
construction: those the scenario fixes, and those bound to a parameter the base does not draw
(a knob's value, the same in every record of that scenario). `explore.read_spec` takes
`exposure: {<cell index>: <weight>}` (a cell that exists, a weight in (0, 1], the weights summing
to at most 1); `init` refuses a weight on a cell with no fixed attribute (its mass is already
its share). `report` writes each cell's `fixed`, `exposure` and `joint_why`; a fixed-value cell
without a weight has no joint; with one, its joint is the conditional times the weight times
its K7 mass (the drawn attributes'), estimand `JOINT_EXPOSED`. `report(summed=True)` adds
`summed_joint` (no interval) or refuses, naming each cell without a joint and why.
`Acceptance.test_explore_acceptance` asserted the old joint (the wet cell's conditional times 1);
it now asserts no joint and the reason.
