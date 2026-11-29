# 211: the asset fetch downloads a dataset without checking the cache disk's free space

**Status:** fixed 2026-11-29 (241; planned with 133, "The fix, as built" below). Filed by 139;
number from 133. **Severity:** medium. A fetch can fill a shared disk, and the first a user hears of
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

## The fix, as built

- **The sizes.** The Hub's revision API gives each file's size with `?blobs=true`
  (huggingface_hub: `dataset_info(files_metadata=True)`); `RevisionInfo.sizes` carries them.
  The manifest has none.
- **The check.** Before a dataset's files are downloaded, `assets.check_room` sums the sizes
  of the files still to download (not those in the cache; for a host's own copy, only those
  its manifest does not cover) and compares them with the free space of the cache's disk (the
  nearest existing parent when the cache is not made yet). A locked set with missing files is
  checked too, sized at its locked commit. Downloads land in `<cache>/tmp` and are renamed in,
  on the same disk, so the peak is the download's size.
- **The margin** (133): after the download, max(10 GiB, 5 % of it) must stay free. It is
  fixed, with no setting, and the refusal names it. 139's case passes: 18.5 GB against 50 GB
  free leaves 31.5 GB.
- **The refusal.** `NoRoom`, an `AssetError` (exit 3), before anything is written: the set,
  the bytes to download, the cache and its disk, the free space, the margin, and the two ways
  out, the host setting `datasets: {<name>: <dir>}` and the host setting `cache`.
- **The notes.** A download over 5 GB is announced with the free space and the `datasets`
  way; with more than one dataset to download it says "checked per dataset, not in total"
  (each is checked just before its own download, 133). A file the Hub gives no size for is
  fetched, with "size unknown ... free space not checked".
- **The tests** (`test_assets.py`, the disk stubbed through `assets._free_bytes`, the fake Hub
  giving sizes with `?blobs=true`): refused with nothing written, and the CLI's exit 3; a set
  that fits, announced; a small one silent; only what is still to download counts; a host
  copy counts only what it downloads; a locked set with missing files; a Hub without sizes;
  several datasets; a cache not made yet.
