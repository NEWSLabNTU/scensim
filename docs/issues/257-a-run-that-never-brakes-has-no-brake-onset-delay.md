# 257: a run that never brakes has no brake_onset_delay

**Status:** fixed on branch issue-257 (243, 2026-12-03): the named extra bin below. Task 6
runs on its own pinned tree (bece5311), so it is not disturbed (133). **Severity:** medium. The likely most important failure
class, a pilot that never brakes for the hazard, cannot become an archive elite when
`brake_onset_delay` is a descriptor: its runs land in the archive's `outside` list. **Found:**
2026-12-03, by 241 and 133, on issue 254's batch output.

## What is seen

`scensim.search_seats.behaviour(traces, "brake_onset_delay")` (main 0179391c; issue 254 gives
the batch the same definition) returns None in two different cases:

- **no onset**: no entity other than the ego starts moving or braking (the hazard never comes);
- **never braked**: there is an onset, but the ego's longitudinal acceleration never stays below
  -1 m/s^2 for three frames after it.

Both are written as null. The archive (`scensim_sampler.archive`, task 1) puts a run with a
missing descriptor in `outside`, and only a failure whose values are all finite numbers outside
the bins in `overflow`, so a failing run that never braked is neither an elite nor counted as
overflow. On issue 254's small CS1 case three of four slots had no braking (delay null,
max_decel 0).

## Why it matters

For an AEB or Autoware, "the hazard came and the ego never braked" is the failure a search most
needs to surface; with this descriptor it is invisible in the archive and its ranking. Task 6
runs as written (its predictions revision 1, sha256 df9782c9...) and its report counts such
failures apart, by cause (133).

## What a fix needs (for the design call)

- Tell the two cases apart: no onset stays undefined (null), never braked gets a value of its
  own.
- Give "never" a bin of its own rather than null: a descriptor may declare named extra bins
  beyond its range (`extra: [never]`), which the archive indexes after the numeric ones, and
  whose base mass is taken over the parameter descriptors only, as for any behaviour descriptor.
  Alternatives: `+inf` mapped to an overflow-side bin (simpler, but JSON has no Infinity and the
  outcome files write non-finite values as null), or a censored value (the time left in the run),
  which mixes "late" with "never".
- The seats executor and the batch runner write the same value (one definition, issue 254).

## Fix (243, 2026-12-03, branch issue-257)

The named extra bin, as above:

- `archive.Descriptor` takes `extra`, a behaviour descriptor's names (each once, non-empty; a
  parameter descriptor is refused one). A value that is one of them goes in its own bin, after
  the numeric ones in the order declared (`[0, 2]` in 4 bins with `extra: [never]`: "never" is
  bin 4). Any other name, and null, stay `outside`. `save` and `load` keep `extra`; a bin's mass
  stays over the parameter descriptors, so `Archive.ranked` ranks an extra bin as any other.
- Overflow: a declared name counts as a value in the grid's terms, so a failure that never
  braked at a parameter value off the grid is `overflow`, counted, not only `outside`.
- `search_seats.behaviour("brake_onset_delay")` is `"never"` for an onset with no braking after
  it, null for no onset; the batch's `search_run` writes the same through `descriptors_of`.
- explore's spec takes `extra: [never]` on a descriptor.

Red first (9 failures), then the fix. confirm reads an archive's bins through `archive.load`
(issue 263) and takes the extra bin with no change of its own;
`test_a_never_braking_elite_is_flagged_in_its_named_bin` pins it, with and without explore's
ranking.
