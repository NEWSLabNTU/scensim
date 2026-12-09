"""The label raster (092 K2.3 R2, batch-executor.md section 11; issue 265): the SimReady ground
label a seats wheel finds on the Isaac world, exported once, so the batch's wheels, which drive
on a plane, give `SurfaceMap.at` the same label (`road_wheels.SlotWheels(labels=...)`).

    python3 -m scensim_batch.ground_labels <map dir> -o town01_labels.npz   # Isaac's Python

The grid covers the map export's points and a margin (`MARGIN`) at `CELL` (0.25 m), in the map
frame. Each cell's label is the one under a downward ray at the cell's centre. The ray starts
`RAY_ABOVE` (1 m) above the nearest map centre point's height and runs `RAY_ABOVE + RAY_BELOW`.
That is a wheel's view: its suspension ray starts at the wheel, so it hits the road and never
a roof or a tree above it (the user's ruling, 2026-12-10). The first collider hit gives the
label, through its SimReady Q-code (`semantics:labels:wikidata_qcode` on it or an ancestor, as
the seats layer reads it). With no hit, or a hit with no ground Q-code, the cell is unlabelled.

The world is `<map dir>/isaac/world.yaml`'s `usd:` (with `${SCENSIM_CARLA_USD}` expanded, as
the Isaac world server reads it). The file names that world and its sha256, and a run on a
world whose file differs is refused (`Raster.check_world`). The hash covers that file only, not
the layers it brings in. The rays are in the world frame: the map point less `map_origin`.

The file is an npz: `grid` (uint8, rows along y, columns along x), `names` (index to label;
0 unlabelled), `origin` (the grid's corner, map frame), `cell`, `world`, `world_sha256`,
`version`. A project names it under its testbench's `ground.<map>.labels`
(`scensim.ground.labels_file`).
"""
import argparse
import hashlib
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

VERSION = 1
CELL = 0.25        # m, the grid's spacing
MARGIN = 5.0       # m, the grid's reach past the map export's points
RAY_ABOVE = 1.0    # m, a ray's start above its cell's ground (a wheel's height)
RAY_BELOW = 2.0    # m, how far below the ground a ray still finds a hit
UNLABELLED = ""


class LabelsError(RuntimeError):
    pass


@dataclass
class Raster:
    grid: np.ndarray            # [ny, nx] uint8, an index into `names`
    names: list                 # index -> label ("" unlabelled)
    origin: tuple               # (x0, y0): the grid's corner, map frame, m
    cell: float                 # m
    world: str                  # the world file as world.yaml names it
    world_sha256: str

    def at(self, x, y):
        """The label at map point (x, y): None when unlabelled or off the raster."""
        i = math.floor((y - self.origin[1]) / self.cell)
        j = math.floor((x - self.origin[0]) / self.cell)
        ny, nx = self.grid.shape
        if not (0 <= i < ny and 0 <= j < nx):
            return None
        return self.names[int(self.grid[i, j])] or None

    def check_world(self, usd):
        """Refused (LabelsError) unless the world file at `usd` is the raster's own."""
        got = sha256(usd)
        if got != self.world_sha256:
            raise LabelsError(f"the label raster was exported from {self.world} (sha256 "
                              f"{self.world_sha256}); the world in use, {usd}, has sha256 {got}: "
                              "export it again (python3 -m scensim_batch.ground_labels)")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def save(r, path):
    np.savez_compressed(path, grid=r.grid.astype(np.uint8), names=np.array(r.names, dtype=str),
                        origin=np.array(r.origin, dtype=np.float64), cell=np.array(r.cell),
                        world=np.array(r.world), world_sha256=np.array(r.world_sha256),
                        version=np.array(VERSION))


def load(path):
    with np.load(path, allow_pickle=False) as z:
        v = int(z["version"]) if "version" in z else None
        if v != VERSION:
            raise LabelsError(f"{path}: label raster version {v}, this scensim reads {VERSION}: "
                              "export it again (python3 -m scensim_batch.ground_labels)")
        return Raster(grid=z["grid"].astype(np.uint8), names=[str(n) for n in z["names"]],
                      origin=tuple(float(a) for a in z["origin"]), cell=float(z["cell"]),
                      world=str(z["world"]), world_sha256=str(z["world_sha256"]))


def map_world(map_dir, env=None):
    """(the world file's path, map_origin) from `<map dir>/isaac/world.yaml`."""
    import yaml
    env = os.environ if env is None else env
    f = Path(map_dir) / "isaac" / "world.yaml"
    with open(f) as fh:
        doc = yaml.safe_load(fh) or {}
    usd = doc.get("usd")
    if not usd:
        raise LabelsError(f"{f}: no usd: (not a USD world)")
    for k, v in env.items():
        usd = usd.replace("${" + k + "}", v)
    if "${" in usd:
        raise LabelsError(f"{f}: usd: {doc['usd']} names an unset variable")
    p = Path(usd)
    if not p.is_absolute():
        p = f.parent / p
    origin = tuple(float(a) for a in (doc.get("map_origin") or (0.0, 0.0, 0.0)))
    return p, origin


def _points(doc):
    pts = [p for ll in doc["lanelets"].values() for p in (ll.get("centerline") or [])]
    if not pts:
        raise LabelsError("the map export has no centre points")
    return np.asarray(pts, dtype=np.float64)


def grid_of(doc, margin=MARGIN, cell=CELL):
    """(x0, y0, nx, ny): the grid over the export's centre points and `margin`."""
    p = _points(doc)
    x0, y0 = p[:, 0].min() - margin, p[:, 1].min() - margin
    nx = max(1, math.ceil((p[:, 0].max() + margin - x0) / cell - 1e-9))
    ny = max(1, math.ceil((p[:, 1].max() + margin - y0) / cell - 1e-9))
    return float(x0), float(y0), nx, ny


def export(doc, raycast, label_of, world, margin=MARGIN, cell=CELL, map_origin=(0.0, 0.0, 0.0),
           progress=None):
    """The raster of map export `doc`. `raycast(origin, direction, distance)`: the first
    collider's path hit (world frame), or None; `label_of(path)`: its ground label or None;
    `world`: (its name, its sha256)."""
    from scipy.spatial import cKDTree
    p = _points(doc)
    tree = cKDTree(p[:, :2])
    x0, y0, nx, ny = grid_of(doc, margin, cell)
    names, index, cache = [UNLABELLED], {UNLABELLED: 0}, {}
    grid = np.zeros((ny, nx), dtype=np.uint8)
    ox, oy, oz = map_origin
    xs = x0 + (np.arange(nx) + 0.5) * cell
    for i in range(ny):
        y = y0 + (i + 0.5) * cell
        _, near = tree.query(np.column_stack([xs, np.full(nx, y)]))
        for j, x in enumerate(xs):
            z = p[near[j], 2]
            hit = raycast((float(x) - ox, float(y) - oy, float(z) + RAY_ABOVE - oz),
                          (0.0, 0.0, -1.0), RAY_ABOVE + RAY_BELOW)
            if hit is None:
                continue
            if hit not in cache:
                cache[hit] = label_of(hit) or UNLABELLED
            name = cache[hit]
            if name not in index:
                if len(names) == 256:
                    raise LabelsError("more than 255 labels")
                index[name] = len(names)
                names.append(name)
            grid[i, j] = index[name]
        if progress is not None:
            progress(i + 1, ny)
    return Raster(grid=grid, names=names, origin=(x0, y0), cell=cell, world=str(world[0]),
                  world_sha256=str(world[1]))


def _isaac_export(map_dir, out, margin, cell):   # pragma: no cover - Isaac only (issue 265)
    """Load the map's world in Isaac Sim, start its physics, and ray it."""
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    try:
        import omni.usd
        from omni.physx import get_physx_scene_query_interface
        from isaacsim.core.api import World
        from scensim_isaac_world import surfaces
        from scensim_isaac_world.surface_layer import QCODE_ATTR
        from scensim_batch.map_export import export as map_export

        doc = map_export(str(map_dir))
        usd, origin = map_world(map_dir)
        with open(Path(map_dir) / "isaac" / "world.yaml") as fh:
            import yaml
            name = (yaml.safe_load(fh) or {})["usd"]
        digest = sha256(usd)
        omni.usd.get_context().open_stage(str(usd))
        world = World(stage_units_in_meters=1.0)
        world.reset()           # the scene query sees colliders once physics has started
        stage = omni.usd.get_context().get_stage()
        query = get_physx_scene_query_interface()

        def raycast(o, d, n):
            hit = query.raycast_closest(o, d, n)
            return hit["collision"] if hit and hit.get("hit") else None

        def label_of(path):
            prim = stage.GetPrimAtPath(path)
            while prim and prim.IsValid() and not prim.IsPseudoRoot():
                attr = prim.GetAttribute(QCODE_ATTR)
                if attr and attr.HasAuthoredValue():
                    return next((surfaces.QCODE_LABELS[c] for c in (attr.Get() or [])
                                 if c in surfaces.QCODE_LABELS), None)
                prim = prim.GetParent()
            return None

        def progress(done, total):
            if done % 100 == 0 or done == total:
                print(f"[ground_labels] row {done}/{total}", flush=True)

        r = export(doc, raycast, label_of, (name, digest), margin, cell, origin, progress)
        save(r, out)
        counts = {r.names[k] or "unlabelled": int(c)
                  for k, c in zip(*np.unique(r.grid, return_counts=True))}
        print(f"[ground_labels] {out}: {r.grid.shape[1]} x {r.grid.shape[0]} at {cell} m, "
              f"{counts}, world {name} sha256 {digest}", flush=True)
    finally:
        app.close()


def main(argv=None):   # pragma: no cover - Isaac only
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("map_dir")
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--margin", type=float, default=MARGIN)
    ap.add_argument("--cell", type=float, default=CELL)
    a = ap.parse_args(argv)
    _isaac_export(a.map_dir, a.out, a.margin, a.cell)
    return 0


if __name__ == "__main__":
    sys.exit(main())
