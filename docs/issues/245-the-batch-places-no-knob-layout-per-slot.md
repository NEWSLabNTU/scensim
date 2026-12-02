# 245: the batch places no knob layout per slot

**Status:** open (listed by 133, 2026-12-02; not built). **Severity:** low. cs3_layout (k9_cs3,
18 runs in 092's replay survey) binds `scensim.knob.works`, a prop layout (092 K9f-b: the works
on west_street, `layouts/Town01/west_street_closed`), and the batch's compiler refuses it as
"the world supports this knob per slot". **Found:** 2026-12-02, diagnosing issue 244.

Unlike issue 244's bindings, a layout is the world's: its barriers are objects every entity
meets, so it cannot be played back with the ego. The batch would need the knob's layout read
and its props instanced per slot, as `zone_layout` already is (subset.WORLD_KNOBS). Until then
cs3_layout stays out of the replay survey.
