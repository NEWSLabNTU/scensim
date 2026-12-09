"""Engine A's wheels on the road condition (092 K2.3 R2, batch-executor.md section 11).

After each substep, per slot and car, every wheel's friction and tyre stiffness for the next
one, by the Isaac world server's own surface layer (`scensim_isaac_world.surface_layer`, one
per slot): the contact point in the map frame (the world's less the slot's origin), the class
there (`SurfaceMap.at`), `WheelSurfaces.update`, written with the car's own setters
(`set_wheel_friction`, `set_wheel_stiffness`, aib's Vehicle). The slot's condition and map are
the ones in force (`road.SlotRoad`), read at every update.

What the batch does not have yet is the ground label: it drives on a plane, not on SimReady's
labelled meshes, so every collider reads unlabelled (the map's zones, else the reference class)
until the label raster (section 11) gives `SurfaceMap.at` the label seats' wheel finds. The soil
layer is refused at compile (R4), so no slot here has a soil zone. Engine A takes this to its
wheels, and turns `applies_road` on, with the GPU part: its Isaac wiring and smoke, the raster,
and the seats agreement on town01_wet.

Imports no Isaac module (surface_layer is plain Python and numpy), but needs aib for the tyre's
filter gain (`surface_layer.filter_grip`), as the seats layer does."""
from scensim_isaac_world import surface_layer


class _Unlabelled:
    """The stage as the surface layer asks it for a collider's ground label: none, every
    collider unlabelled, until the label raster."""

    def GetPrimAtPath(self, path):
        return None


class SlotWheels:
    """The wheels of every slot's cars on that slot's road: `road` the slots' `road.SlotRoad`,
    `origins` each slot's origin in the batch's world frame (x, y), m."""

    def __init__(self, road, origins):
        self.road = road
        self.layers = [surface_layer.SurfaceLayer(_Unlabelled(), road.map(k),
                                                  map_origin=(-float(ox), -float(oy), 0.0))
                       for k, (ox, oy) in enumerate(origins)]

    def update(self, k, vehicle, speed, dt):
        """After a substep of `dt` s: slot `k`'s car `vehicle` (aib's Vehicle: `contacts`,
        `wheel_states`, the setters), at forward `speed` m/s, gets each wheel's friction and
        stiffness for the next one."""
        layer = self.layers[k]
        layer.condition, layer.map = self.road.condition(k), self.road.map(k)
        layer.update(vehicle, speed, dt)

    def reset(self, k, vehicle_path):
        """Slot `k`'s car at `vehicle_path` was reset (a teleport): its wheels snap to the
        ground at the next update."""
        self.layers[k].reset(vehicle_path)
