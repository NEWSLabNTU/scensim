"""A GNSS fix's latitude and longitude in the map frame (issue 202): the simple pilot's side of
the projector the vehicle bridges make their fixes through.

The bridges make each fix from the antenna's map position through the exact inverse of the
projector the map declares in `map_projector_info.yaml` (acb's map_projector.rs, aib's frames;
scensim issue-doc 195), and Autoware's gnss_poser projects it back the same way. This module is
that forward projection, in pure Python:

- `TransverseMercator`: WGS84 about `map_origin` (latitude, longitude, altitude: the origin is
  (0, 0, 0)), scale `scale_factor` (0.9996 when the file has none, Autoware's loader default);
- `MGRS`: UTM in the zone of `mgrs_grid` (a 100 km square like 51RUH), less the square's
  south-west corner;
- no file, or a file without `projector_type`: CARLA's convention, a transverse Mercator at
  (0, 0), scale 1.0 (what every CARLA town declares and acb takes without a map);
- `Local` and its kin have no geographic inverse: a GNSS pose is refused on such a map, as the
  bridges refuse a GNSS there.

The series is Krueger's to n^6 (Karney 2011), as acb's: well under a millimetre within 1000 km
of the central meridian, what GeographicLib (Autoware's) computes.
"""

import math
from dataclasses import dataclass
from pathlib import Path

A = 6378137.0
F = 1 / 298.257223563
DEFAULT_SCALE = 0.9996
LOCAL_KINDS = ("Local", "local", "LocalCartesian", "LocalCartesianUTM")


class ProjectorError(ValueError):
    """The map's projector cannot place a GNSS fix: the message says why."""


def _series():
    n = F / (2 - F)
    n2, n3, n4, n5, n6 = n * n, n ** 3, n ** 4, n ** 5, n ** 6
    a = A / (1 + n) * (1 + n2 / 4 + n4 / 64 + n6 / 256)
    alpha = (n / 2 - 2 * n2 / 3 + 5 * n3 / 16 + 41 * n4 / 180 - 127 * n5 / 288
             + 7891 * n6 / 37800,
             13 * n2 / 48 - 3 * n3 / 5 + 557 * n4 / 1440 + 281 * n5 / 630
             - 1983433 * n6 / 1935360,
             61 * n3 / 240 - 103 * n4 / 140 + 15061 * n5 / 26880 + 167603 * n6 / 181440,
             49561 * n4 / 161280 - 179 * n5 / 168 + 6601661 * n6 / 7257600,
             34729 * n5 / 80640 - 3418889 * n6 / 1995840,
             212378941 * n6 / 319334400)
    beta = (n / 2 - 2 * n2 / 3 + 37 * n3 / 96 - n4 / 360 - 81 * n5 / 512 + 96199 * n6 / 604800,
            n2 / 48 + n3 / 15 - 437 * n4 / 1440 + 46 * n5 / 105 - 1118711 * n6 / 3870720,
            17 * n3 / 480 - 37 * n4 / 840 - 209 * n5 / 4480 + 5569 * n6 / 90720,
            4397 * n4 / 161280 - 11 * n5 / 504 - 830251 * n6 / 7257600,
            4583 * n5 / 161280 - 108847 * n6 / 3991680,
            20648693 * n6 / 638668800)
    delta = (2 * n - 2 * n2 / 3 - 2 * n3 + 116 * n4 / 45 + 26 * n5 / 45 - 2854 * n6 / 675,
             7 * n2 / 3 - 8 * n3 / 5 - 227 * n4 / 45 + 2704 * n5 / 315 + 2323 * n6 / 945,
             56 * n3 / 15 - 136 * n4 / 35 - 1262 * n5 / 105 + 73814 * n6 / 2835,
             4279 * n4 / 630 - 332 * n5 / 35 - 399572 * n6 / 14175,
             4174 * n5 / 315 - 144838 * n6 / 6237,
             601676 * n6 / 22275)
    return a, alpha, beta, delta, math.sqrt(F * (2 - F))


_A, _ALPHA, _BETA, _DELTA, _E = _series()


def tm_forward(lat, dlon, k0):
    """(easting, northing) in metres of (lat, lon - lon0) in degrees, scale k0, no false
    origin."""
    phi, lam = math.radians(lat), math.radians(dlon)
    t = math.sinh(math.atanh(math.sin(phi)) - _E * math.atanh(_E * math.sin(phi)))
    xi1 = math.atan2(t, math.cos(lam))
    eta1 = math.atanh(math.sin(lam) / math.sqrt(1 + t * t))
    xi, eta = xi1, eta1
    for j, a in enumerate(_ALPHA):
        k = 2 * (j + 1)
        xi += a * math.sin(k * xi1) * math.cosh(k * eta1)
        eta += a * math.cos(k * xi1) * math.sinh(k * eta1)
    return k0 * _A * eta, k0 * _A * xi


def tm_inverse(e, n, lon0, k0):
    """(lat, lon) in degrees of (easting, northing) about central meridian lon0, scale k0."""
    xi, eta = n / (k0 * _A), e / (k0 * _A)
    xi1, eta1 = xi, eta
    for j, b in enumerate(_BETA):
        k = 2 * (j + 1)
        xi1 -= b * math.sin(k * xi) * math.cosh(k * eta)
        eta1 -= b * math.cos(k * xi) * math.sinh(k * eta)
    chi = math.asin(math.sin(xi1) / math.cosh(eta1))
    phi = chi
    for j, d in enumerate(_DELTA):
        phi += d * math.sin(2 * (j + 1) * chi)
    lam = math.atan2(math.sinh(eta1), math.cos(xi1))
    return math.degrees(phi), lon0 + math.degrees(lam)


@dataclass(frozen=True)
class Projector:
    """The map's declared projector. `kind` TransverseMercator (lat0, lon0, alt0, k0) or MGRS
    (zone, north, e0, n0: the square's south-west corner in UTM metres)."""

    kind: str
    lat0: float = 0.0
    lon0: float = 0.0
    alt0: float = 0.0
    k0: float = 1.0
    zone: int = 0
    north: bool = True
    e0: float = 0.0
    n0: float = 0.0

    @classmethod
    def from_fields(cls, projector_type, origin, scale_factor, mgrs_grid, where=""):
        """From `map_projector_info.yaml`'s fields: origin (lat, lon, alt) or None."""
        if projector_type == "TransverseMercator":
            if origin is None:
                raise ProjectorError(f"{where}map_projector_info: a TransverseMercator projector "
                                     "without map_origin")
            k0 = DEFAULT_SCALE if scale_factor in (None, "") else float(scale_factor)
            lat0, lon0, alt0 = (float(v) for v in origin)
            if not (k0 > 0 and math.isfinite(lat0) and math.isfinite(lon0)):
                raise ProjectorError(f"{where}map_projector_info: TransverseMercator at "
                                     f"({lat0}, {lon0}), scale {k0}")
            return cls("TransverseMercator", lat0, lon0, alt0, k0)
        if projector_type == "MGRS":
            if not mgrs_grid:
                raise ProjectorError(f"{where}map_projector_info: an MGRS projector without "
                                     "mgrs_grid")
            return _mgrs_square(str(mgrs_grid), where)
        if projector_type in LOCAL_KINDS:
            raise ProjectorError(
                f"{where.rstrip(': ')}: the map's projector_type is {projector_type}: a GNSS fix "
                "has no map position through it, so the simple pilot cannot localise on this "
                "map (pose_source: sensors)")
        raise ProjectorError(f"{where}map_projector_info: projector_type {projector_type}: a "
                             "GNSS fix is placed only through TransverseMercator and MGRS")

    @classmethod
    def from_map_dir(cls, map_dir):
        """The projector of a map directory; CARLA's default with no map, no file, or a file
        without projector_type."""
        if not map_dir:
            return CARLA_DEFAULT
        path = Path(map_dir) / "map_projector_info.yaml"
        if not path.is_file():
            return CARLA_DEFAULT
        import yaml
        doc = yaml.safe_load(path.read_text()) or {}
        kind = doc.get("projector_type")
        if not kind:
            return CARLA_DEFAULT
        o = doc.get("map_origin")
        origin = None
        if isinstance(o, dict) and o.get("latitude") is not None and \
                o.get("longitude") is not None:
            origin = (o["latitude"], o["longitude"], o.get("altitude") or 0.0)
        return cls.from_fields(str(kind), origin, doc.get("scale_factor"),
                               doc.get("mgrs_grid"), where=f"{map_dir}: ")

    def to_map(self, lat, lon, alt):
        """The map point (x east, y north, z) of a fix (degrees, metres)."""
        if self.kind == "TransverseMercator":
            x, y = tm_forward(lat, lon - self.lon0, self.k0)
            _, y0 = tm_forward(self.lat0, 0.0, self.k0)
            return x, y - y0, alt - self.alt0
        lon0 = self.zone * 6.0 - 183.0
        e, n = tm_forward(lat, lon - lon0, DEFAULT_SCALE)
        return (e + 500000.0 - self.e0,
                n + (0.0 if self.north else 10000000.0) - self.n0, alt)

    def from_map(self, x, y, z):
        """The fix (lat, lon, alt) of a map point: what the bridges publish (the fake world)."""
        if self.kind == "TransverseMercator":
            _, y0 = tm_forward(self.lat0, 0.0, self.k0)
            lat, lon = tm_inverse(x, y + y0, self.lon0, self.k0)
            return lat, lon, self.alt0 + z
        lon0 = self.zone * 6.0 - 183.0
        northing = self.n0 + y - (0.0 if self.north else 10000000.0)
        lat, lon = tm_inverse(self.e0 + x - 500000.0, northing, lon0, DEFAULT_SCALE)
        return lat, lon, z


CARLA_DEFAULT = Projector("TransverseMercator", 0.0, 0.0, 0.0, 1.0)


def _mgrs_square(grid, where=""):
    """An MGRS 100 km square (`<zone><band><column><row>`): acb's mgrs_square."""
    g = grid.strip().upper()
    bad = ProjectorError(f"{where}map_projector_info: mgrs_grid {grid}: not a 100 km square "
                         "like 51RUH")
    digits = ""
    for ch in g:
        if not ch.isdigit():
            break
        digits += ch
    letters = g[len(digits):]
    if not digits or not 1 <= int(digits) <= 60 or len(letters) != 3:
        raise bad
    zone = int(digits)
    bands, rows = "CDEFGHJKLMNPQRSTUVWX", "ABCDEFGHJKLMNPQRSTUV"
    cols = ("ABCDEFGH", "JKLMNPQR", "STUVWXYZ")[(zone - 1) % 3]
    if letters[0] not in bands or letters[1] not in cols or letters[2] not in rows:
        raise bad
    band = bands.index(letters[0])
    north = letters[0] >= "N"
    e0 = (cols.index(letters[1]) + 1) * 100000.0
    row = (rows.index(letters[2]) + 20 - (5 if zone % 2 == 0 else 0)) % 20
    _, band_n = tm_forward(-80.0 + 8.0 * band, 0.0, DEFAULT_SCALE)
    band_n = band_n if north else band_n + 10000000.0
    n0 = row * 100000.0
    while n0 + 100000.0 <= band_n - 100000.0:
        n0 += 2000000.0
    return Projector("MGRS", zone=zone, north=north, e0=e0, n0=n0)
