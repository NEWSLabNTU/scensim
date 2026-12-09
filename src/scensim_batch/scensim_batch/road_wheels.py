"""Engine A's wheels on the road condition (092 K2.3 R2, batch-executor.md section 11).

After each substep, per slot and car, every wheel's friction and tyre stiffness for the next
one, by the Isaac world server's own surface layer (`scensim_isaac_world.surface_layer`, one
per slot): the contact point in the map frame (the world's less the slot's origin), the class
there (`SurfaceMap.at`), `WheelSurfaces.update`, written with the car's own setters
(`set_wheel_friction`, `set_wheel_stiffness`, aib's Vehicle). The slot's condition and map are
the ones in force (`road.SlotRoad`), read at every update.

Before each substep `place` runs the layer's own `place`: on a world without the road layer
(every batch world) that is the car's anti-roll bars (roadmap 066 R5,
`scensim_isaac_world.roll_bars`), which PhysX's vehicle does not have: each bar's force on the
body at the wheel's attachment (`apply_force`, world frame, as the seats host's
`apply_force_at_pos`) and each wheel's friction scaled by its load with the bar, a scale
`update` keeps. Seats' car has them on every world, so engine A runs `place` and `update` on
every run, a road condition or not (the user's ruling of 2026-12-09, on 243's review).

The ground label is the one input the batch does not have: it drives on a plane, not on
SimReady's labelled meshes. Without a label raster every collider reads unlabelled (the map's
zones, else the reference class). With one (`labels`, `ground_labels.Raster`; issue 265) each
wheel on the ground reads the label of the raster's cell under its map point, which the layer
sees as a collider carrying that label's Q-code. The soil
layer is refused at compile (R4), so no slot here has a soil zone. Engine A takes this to its
wheels, and turns `applies_road` on, with the GPU part: its Isaac wiring and smoke, the raster,
and the seats agreement on town01_wet.

Imports no Isaac module (surface_layer is plain Python and numpy), but needs aib for the tyre's
filter gain (`surface_layer.filter_grip`), as the seats layer does."""
from types import SimpleNamespace

from scensim_isaac_world import surface_layer, surfaces

# A wheel's ground as the layer sees it with a raster: a stand-in collider per label
LABEL_PATH = "/scensim_batch/ground_labels/"
QCODE_OF = {label: q for q, label in surfaces.QCODE_LABELS.items()}


class _Unlabelled:
    """The stage as the surface layer asks it for a collider's ground label: none, every
    collider unlabelled, until the label raster."""

    def GetPrimAtPath(self, path):
        return None


class _Attr:
    def __init__(self, q):
        self.q = q

    def HasAuthoredValue(self):
        return self.q is not None

    def Get(self):
        return [self.q]


class _LabelPrim:
    def __init__(self, label):
        self.label = label

    def GetAttribute(self, name):
        return _Attr(QCODE_OF.get(self.label)) if name == surface_layer.QCODE_ATTR else None

    def IsValid(self):
        return True

    def IsPseudoRoot(self):
        return False

    def GetParent(self):
        return None


class _RasterLabels:
    """The stage as the surface layer asks it for a collider's label, over the raster's stand-in
    colliders (LABEL_PATH + label); any other path unlabelled."""

    def GetPrimAtPath(self, path):
        if path and path.startswith(LABEL_PATH):
            return _LabelPrim(path[len(LABEL_PATH):])
        return None


class _OnRaster:
    """aib's Vehicle as the layer reads it, but for its contacts: each on the raster's stand-in
    collider for the label under it. The car's own contacts are left as they are."""

    def __init__(self, vehicle, contacts):
        self._vehicle, self.contacts = vehicle, contacts

    def __getattr__(self, name):
        return getattr(self._vehicle, name)


def _on(c, shape):
    if hasattr(c, "_replace"):          # aib's Contact
        return c._replace(shape=shape)
    return SimpleNamespace(**{**vars(c), "shape": shape})


class SlotWheels:
    """The wheels of every slot's cars on that slot's road: `road` the slots' `road.SlotRoad`,
    `origins` each slot's origin in the batch's world frame (x, y), m. `apply_force(body
    path, force, position)`, world frame, N and m: a force on a car's body for the next
    substep (the anti-roll bars'); None: the bars scale the friction only. `labels`: the label
    raster (`ground_labels.Raster`, map frame), else every wheel's ground unlabelled."""

    def __init__(self, road, origins, apply_force=None, labels=None):
        self.road, self.labels = road, labels
        self.origins = [(float(ox), float(oy)) for ox, oy in origins]
        stage = _RasterLabels() if labels is not None else _Unlabelled()
        self.layers = [surface_layer.SurfaceLayer(stage, road.map(k),
                                                  map_origin=(-float(ox), -float(oy), 0.0),
                                                  apply_force=apply_force)
                       for k, (ox, oy) in enumerate(origins)]

    def place(self, k, vehicles, dt):
        """Before a substep of `dt` s: slot `k`'s cars `vehicles` (aib's Vehicle: `last`,
        `contacts`, `p`, the setters) get their anti-roll bars' forces and friction scale."""
        layer = self.layers[k]
        layer.condition, layer.map = self.road.condition(k), self.road.map(k)
        layer.place(vehicles, dt)

    def update(self, k, vehicle, speed, dt):
        """After a substep of `dt` s: slot `k`'s car `vehicle` (aib's Vehicle: `contacts`,
        `wheel_states`, the setters), at forward `speed` m/s, gets each wheel's friction and
        stiffness for the next one."""
        layer = self.layers[k]
        layer.condition, layer.map = self.road.condition(k), self.road.map(k)
        if self.labels is not None and vehicle.contacts is not None:
            ox, oy = self.origins[k]
            vehicle = _OnRaster(vehicle, [
                _on(c, LABEL_PATH + (self.labels.at(c.position[0] - ox, c.position[1] - oy)
                                     or surfaces.UNLABELLED)) if c.on_ground else c
                for c in vehicle.contacts])
        layer.update(vehicle, speed, dt)

    def reset(self, k, vehicle_path):
        """Slot `k`'s car at `vehicle_path` was reset (a teleport): its wheels snap to the
        ground at the next update."""
        self.layers[k].reset(vehicle_path)
