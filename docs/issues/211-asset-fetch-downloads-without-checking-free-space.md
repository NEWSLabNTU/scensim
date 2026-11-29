# 211: the asset fetch downloads a dataset without checking the cache disk's free space

**Status:** open, unowned (filed by 139; number from 133, 2026-11-29). The fix comes later, asked
of 133 first. **Severity:** medium. A fetch can fill a shared disk, and the first a user hears of
it is the disk being full, for them and for everyone else on it.

## What happened

On newslab-server139, `scensim assets fetch .` in an Isaac project (`carla-0.9.16-isaac-usd`,
take `[Town01, vehicles]`, about 18.5 GB: vehicles 17 GB, Town01 1.4 GB) began downloading into
the host cache, `~/.cache/scensim`. That is on `/home`, a shared disk at 100 % with 50 GB free.
139 saw the cache grow and stopped the fetch after about 70 MB. Nothing checked the free space
first: `assets.fetch` has no free-space check (no `shutil.disk_usage` or `statvfs`), and the set's
size is not compared with anything.

The host had its own copy of the set all along (`/mnt/wd/aeon/carla-usd`, the dataset's
MANIFEST). Named in the host setting `datasets` (here in the project's `.scensim/local.yaml`,
`datasets: {carla-0.9.16-isaac-usd: /mnt/wd/aeon/carla-usd}`), the fetch then reported
"the host's copy /mnt/wd/aeon/carla-usd, 11849 file(s)", "0 downloaded", and linked
`assets/carla-usd` to it. Nothing told the user that this setting existed.

## The fix, not built

- Before downloading, sum the sizes of the files still to fetch and compare them with the cache
  disk's free space. Refuse by name when they do not fit with a margin, naming the set, the size,
  the disk, its free space, and the two ways out: the host setting `datasets` for a copy the host
  already has, or the host setting `cache` for another disk.
- Say the same, as a note, whenever a set larger than a few GB is about to be downloaded.
- A test with a stub disk that is too small: refused, nothing written.
