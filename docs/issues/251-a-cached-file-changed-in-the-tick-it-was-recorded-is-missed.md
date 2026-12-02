# 251: a cached file changed in the tick its stat key was recorded is missed

**Status:** fixed 2026-12-02 (243, assigned by 133): a stat key is recorded only once the
coarse clock has passed its file's ctime. **Severity:** medium. `assets check` takes a
cached file as unchanged when its stat key (size, mtime, ctime, inode) is the one it was last
hashed under (roadmap 077, G35). A file rewritten at the same size within the same clock tick as
that key was recorded keeps all four, so the change is missed: the check passes files that are
not the locked ones. **Found:** 2026-12-02: src/scensim/test/test_assets.py::
test_a_changed_file_is_caught failed about 4 runs in 10 on main fe81560c (NXP 175's
measurement), `[x] = assets.check(p)` -> "ValueError: not enough values to unpack (expected 1,
got 0)".

## Cause

The test fetches a dataset (which records each file's stat key), rewrites one cached file at the
same size, in place, and sets its mtime back by hand. Size, mtime and inode then match the record
by construction; ctime is left to tell the change, as G35's comment says: "ctime cannot be set
back by hand, so a changed file is still hashed and caught".

ctime cannot be set back, but it does not always move. Linux stamps it from the coarse real-time
clock (CLOCK_REALTIME_COARSE, one tick: 1 ms on this host's 6.8 kernel, HZ=1000; 4 ms at
HZ=250), not the fine one. Measured on host 243's ext4 (2026-12-02):

- a file rewritten right after a write: the same ctime in 192 of 200 rewrites;
- the ctime of a write lies between the coarse clock read just before and just after it: 300 of
  300;
- once the coarse clock has passed a file's ctime, a rewrite gets a later ctime: 0 of 300 the
  same.

So the fast path is sound for any change made after the tick in which the key was recorded, and
blind to one made inside it. The test's rewrite follows the fetch's last record by under a
millisecond often enough to land in that tick 4 times in 10. Outside tests the window is one tick
after a file is hashed or downloaded, so the real case is rare (another process rewriting a
just-fetched file), but the check's promise is "the files a stack would load are the locked
ones" (issue 129), and it is broken for it.

Not ext4's timestamp granularity as such (its timestamps are nanosecond fields), and not a
size-plus-mtime fast path (ctime and the inode are in the key): the coarse clock behind ctime.

## Fix

The fast path is meant to be trusted (G35: hashing a 19 GB dataset on every call took minutes),
so the change detection is made sound rather than dropped: a stat key is recorded only once the
coarse clock has passed the file's ctime, waiting the tick out (at most one tick) first. In
`Verified.digest` the wait comes before the file is read, so the digest is of content no later
change can share a ctime with; in `Verified.record` (a file just downloaded) before its key is
taken. If the clock has not passed the ctime within 50 ms (a filesystem whose clock runs ahead of
this host's), the digest is not recorded and the file is hashed again next time.

The red test is deterministic: it drives a fake coarse clock and a ctime that only moves with
it, so a rewrite in the recording tick is certain, not a 4-in-10 chance.

## Result (2026-12-02, host 243)

The three tests with the fake clock: 2 of 3 failed on main's `assets.py` in 8 of 8 runs (the
check returned the stale digest), and pass with the fix; the third (an unchanged file is not
hashed again) passes on both. test_assets.py: 53 passed, 3 runs, 24.9 s, as main's 50 in 24.9 s.
test_a_changed_file_is_caught alone, 50 runs each: 0 failures on main's code and 0 with the fix
on this host, idle; NXP 175's 4 in 10 was measured elsewhere, so the flake's rate is a host's
and its load's, and the deterministic tests are what pin the fix.
