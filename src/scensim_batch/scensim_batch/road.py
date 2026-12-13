"""The road condition per slot (092 K2.3's remainder, batch-executor.md section 11).

SSv2 does nothing with a RoadCondition but hand it to the simulator (openscenario_interpreter
environment_action.cpp 105-116; the action ends as it starts, 36-38), so it changes only what
drives on physics. The batch's reference is the Isaac world server, which turns it into each
wheel's friction (`scensim_isaac_world.surface_layer`): this module keeps the condition in force
per slot and gives a wheel's friction by that server's own rule (`scensim_isaac_world.surfaces`,
plain numpy, no Isaac in it): one rule, two callers.

R1 (this module, compile and the storyboard): the condition per slot, checked against the slot's
surface map as the world server checks it. R2 (engine A's wheels, `road_wheels`) runs the
seats surface layer per slot on it; until engine A is wired to it an engine with physics
refuses a run with a road condition (`BatchRun`). The soil layer (zones with `soil:`, `scensim.ruts`) is refused by name, batch
pending (R4)."""
from scensim_isaac_world import surfaces

PENDING = "batch pending"


class RoadError(ValueError):
    pass


def _refuse_soil(smap, properties, where):
    soil = [z.id for z in smap.zones if z.soil]
    problems = []
    if soil:
        problems.append(f"{where}: surface map {smap.path} has soil zone(s) "
                        f"{', '.join(soil)}: the soil layer (sinkage, resistance, ruts) is "
                        f"{PENDING} (batch-executor.md section 11, R4)")
    if surfaces.RUTS_PROPERTY in (properties or {}):
        problems.append(f"{where}: {surfaces.RUTS_PROPERTY}: the soil layer's rut sets are "
                        f"{PENDING} (R4)")
    if problems:
        raise RoadError("\n".join(problems))


def check(friction_scale, wetness, properties, surface_maps, base=None, where="RoadCondition"):
    """A RoadCondition as the Isaac world server takes it: `(surfaces.RoadCondition, the map
    with the zone fields and label classes the properties set)`. `surface_maps` {name: file}
    are the maps `scensim.surface_map` can name (the testbench's `ground.<map>.surface_maps`);
    `base` the map in force before (None: the world's own, which on Town01 is none: every
    wheel on the reference class). RoadError lists every problem."""
    base = base if base is not None else surfaces.parse({}, surfaces.NO_MAP)
    maps = dict(surface_maps or {})

    def named(name):
        if name not in maps:
            raise surfaces.SurfaceError(
                f"no surface map {name!r} (the testbench's: {', '.join(sorted(maps)) or 'none'})")
        return surfaces.load(maps[name])

    try:
        condition, smap = surfaces.road_condition(base, friction_scale, wetness, properties,
                                                  named)
    except surfaces.SurfaceError as e:
        raise RoadError(f"{where}: {e}") from None
    _refuse_soil(smap, properties, where)
    return condition, smap


def default(base=None):
    """The road state before any condition: scale 1, dry, on the world's own map: `base` (a
    project's, issue 300), else none."""
    return (surfaces.RoadCondition(),
            base if base is not None else surfaces.parse({}, surfaces.NO_MAP))


def world_map(path, where):
    """The world's own surface map, the file `path` (a project's base map, which the Isaac world
    server loads at world start: issue 300), checked as a map in force: a soil zone is batch
    pending (R4) even with no RoadCondition. RoadError names it."""
    try:
        smap = surfaces.load(path)
    except (OSError, surfaces.SurfaceError) as e:
        raise RoadError(f"{where}: {e}") from None
    _refuse_soil(smap, None, where)
    return smap


class SlotRoad:
    """The road condition in force per slot: `init` (N `(condition, map)`, the Init's, or the
    default) at reset, a Story's from the tick its action starts (`set`)."""

    def __init__(self, init):
        self.init = list(init)
        self.now = list(self.init)

    def reset(self, mask=None):
        for k in range(len(self.now)):
            if mask is None or bool(mask[k]):
                self.now[k] = self.init[k]

    def set(self, mask, states):
        """Slots where `mask`: the state `states[k]` (the whole road state, replacing the
        last; zones it does not name as its map has them)."""
        for k in range(len(self.now)):
            if bool(mask[k]):
                self.now[k] = states[k]

    def condition(self, k):
        return self.now[k][0]

    def map(self, k):
        return self.now[k][1]


def wheel_friction(condition, smap, x, y, label, tire_friction, speed):
    """A wheel's friction at map point (x, y) on ground `label` (a SimReady label, or None) at
    forward `speed`: the rig's `tire_friction` times the Isaac layer's peak for the class
    there, the condition and any standing water (`surfaces.peak_mu`), before its distance
    filter and past-the-peak fall (`WheelSurfaces.update`, which engine A's wheels run, R2)."""
    surface = smap.at(x, y, label)
    return tire_friction * surfaces.peak_mu(smap.table, surface, condition, speed)
