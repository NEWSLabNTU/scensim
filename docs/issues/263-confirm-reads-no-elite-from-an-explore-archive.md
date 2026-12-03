# 263: confirm reads no elite from an explore archive

**Status:** fixed in code and tests 2026-12-03, on branch issue-263, to ride the next stack
(number from 133; written and owned by 241, review by 243, who owns the module).
**Severity:** high. Step 8 task 6's confirm half cannot run: confirm opened from an explore
archive flags no record. **Found:** 2026-12-03, by 241, opening task 6 r3's confirm on
the scored batch's archive.

## What is seen

`scensim confirm open ex/archive.json --records ... --outcomes ... --max-flagged 20` on r3's
scored batch (Town01, seed 41; the archive holds 83 bins, 64 of them with an elite at a score at
most 0) writes a plan with **0** flagged records. The plan (`confirms/task6_r3`, sha256
e6497c6e...) is frozen and is not run.

## Why

- `scensim.confirm._archive_elites` reads the archive's `elites` key. The archive's writer,
  `scensim_sampler.archive.save`, has never written one: it writes `bins`, a list of
  `{bin, elite, runs}`. So an archive written by explore always gives an empty flagged set, and
  `open` succeeds as long as a pass sample is asked for.
- `test_confirm`'s archive fixture is written by hand with an `elites` key, so the tests agreed
  with the reader and not with the writer.
- `--max-flagged N` keeps the first N flagged records in the file's order (for an archive, the
  bins' order). Task 6's plan asks for at most 20 by bin mass, the order explore's report ranks
  the elites in (`Archive.ranked` over `bin_masses`, section 2.5).

## The fix

- confirm reads the archive's real schema, `bins`, through `scensim_sampler.archive`.
- The flagged set's order and its cut come from explore's ranking, not from a second
  computation: `confirm open` takes the explore report (`--ranking`, scensim.explore/1) and
  keeps its ranked elites at a score at most 0, by bin mass, largest first (confirm sorts them
  by mass and bin itself, as `Archive.ranked` does). The ranked bins must be exactly the
  archive's, each ranked elite the archive's elite of its bin, and the report's system the
  archive's, or `open` is refused as a stale report. The plan records the report's path and
  sha256 and each flagged record's mass.
- `--max-flagged` without a ranking is refused: an order by mass needs one.
- `test_confirm`'s archive is written by `scensim_sampler.archive.save` from inserted runs, and
  its ranking by `Archive.ranked`, so the formats cannot drift apart again.

## Checked on r3's data

On r3's scored batch, `confirm open ex/archive.json --ranking report.json --max-flagged 20`
(pass sample 20, seed 41, into a scratch directory, not run) flagged 20 records, by mass 0.06857
first (the report's top-ranked bin) down to 0.05039.
