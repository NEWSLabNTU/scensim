# 227: `t3.py record` marks later suites +dirty from its own output

**Status:** fixed 2026-12-02 (243; "The fix" below). Found by 241 (number from 133,
2026-12-01). **Severity:** low. A reference can name its recorder
`<sha>+dirty` when the tree was clean, a stamp that is not true and stays until the next
re-record. **Found:** 2026-12-01, re-recording the four Isaac T3 references at de748019.

## What happens

`t3.py record --only A B C D` records the suites one after another in one invocation. For each
it writes `<suite>.csv` and `<suite>.json` under `scenarios/t3-references/`, and stamps
`recorded_with` with `commit()` (scripts/t3.py, at de748019 line 203): git's short HEAD,
plus `+dirty` when git's status (tracked files only) lists anything. After the
first suite's files are written the tree lists them, so every later suite's `recorded_with`
reads `<sha>+dirty`. The printed line ("recorded with t3.py at ...", line 916) calls `commit()`
again after the write, so it says `+dirty` even for the first suite, whose file does not.

Seen on host 241 at de748019, from a clean tree (`git status` empty before the record):
`isaac_basic/towns` recorded `de748019`, and `rear_contact`, `road` and `rough` recorded
`de748019+dirty`. NAS: `~/nas/home/2026-12-01 t3 isaac reference re-record (241)/`
(`record2.log`, `new-refs-snapshot/`).

## The workaround used

`record` only reads results that already exist, so each suite was recorded in its own invocation
with the reference files reset between them (a checkout of `scenarios/t3-references`); each then
names `de748019` clean, and no run was repeated. The references landed that way.

## The fix

Compute `recorded_with` once, before the first suite is written, and use that value for every
suite and the printed line. A test: record two suites from a clean tree in one invocation and
check both stamps are clean; and from a dirty tree, both `+dirty`. Code, so it goes through a
gate.

Done 2026-12-02 (243): `t3.py` reads `commit()` once, before the first suite is written, and
stamps every suite and the printed line with that value. The test
(scripts/test_t3.py, `test_one_record_stamps_every_suite_with_the_tree_as_it_was_before_writing`)
records two suites in one invocation with `commit()` standing for git's view: clean until a
reference file exists, or dirty from the start. Both stamps and both printed lines read clean,
then both `+dirty`. It failed first on the old code (the first suite's printed line read
`+dirty`).
