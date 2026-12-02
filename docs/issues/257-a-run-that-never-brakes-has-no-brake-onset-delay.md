# 257: a run that never brakes has no brake_onset_delay

**Status:** open (number from 133, 2026-12-03; written by 241). Doc only; code after the
testing framework's step 8 task 6 (133). **Severity:** medium. The likely most important failure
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
