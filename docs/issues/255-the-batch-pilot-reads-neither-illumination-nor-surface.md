# 255: the batch pilot reads neither illumination nor surface

> **On GitHub:** [#53](https://github.com/NEWSLabNTU/scensim/issues/53) since the cutover (2026-12-03). This file is history (doc-255); findings go there as comments.

**Status:** open, unassigned (number from 133, 2026-12-03; written by 241). It needs measured
effects, not invented ones. **Severity:** medium. A search over cells that differ only in
illumination or surface runs the same system in every cell on the batch, so the explore loop's
bandit has no signal there and an archive cannot tell the cells apart. **Found:** 2026-12-03, by
241, writing the predictions of the testing framework's step 8 task 6 (sha256 135ec191..., on
NAS).

## What is seen

Task 6 explores CS1's walker dart-out over the cells illumination x surface (day/night x
dry/wet, occluder van) on the batch, with the surrogate pilot. Each cell is a scenario that fixes
its attributes as properties (`scensim.cell.illumination`, `scensim.cell.surface`). On main
8c18b7a0 nothing on the batch reads either:

- the surrogate pilot, `scensim_batch.pointmass.AebTtc`, brakes at a fixed `DECEL` 6 m/s^2 once
  the time to collision with the walker drops under a fixed `TTC` 1.5 s (`pointmass.py` line 22:
  "invented"), whatever the surface;
- the point mass has no tyre or friction model, so a wet surface cannot lengthen a stop;
- the search's base, `cs1_gap_acceptance_k11d.yaml`, fixes `ttc_entry` at the CS1 model's day
  case, so night does not change the walker's entry either;
- no sensor is modelled, so night cannot delay detection.

So the four cells are one system with one failure rate. On seats (CARLA, Isaac) the simulators
do render night and wet roads, and the simple pilot's lidar AEB or Autoware may well differ by
cell.

## Why it matters

- The explore loop's bandit chooses cells by their rewards; with equal cells its pulls are
  noise, and a task that means to test the search across cells tests only its plumbing (133's
  call for task 6: accepted as such, its predictions say so).
- A batch search's per-cell conditionals cannot rank cells, and a surrogate's failure in one cell
  says nothing about the others' difference on seats.

## What a fix needs

Measured effects, not invented ones (133): the surface's effect on the stopping distance (from a
simulator's tyre model, as the Isaac world server's `surfaces` already gives the wheels, or from
data), and illumination's effect on detection (from seats runs of the lidar AEB or Autoware by
cell). Until then a batch search over these cells is a plumbing test, and a report of one says
so. No code change is proposed here.
