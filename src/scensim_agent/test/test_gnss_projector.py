"""The simple pilot's GNSS projector (issue 202): a fix's latitude and longitude to the map
frame, through the projector the map declares, as the vehicle bridges make the fix (acb's
map_projector.rs, aib's frames) and Autoware's gnss_poser reads it.

The vectors (data/gnss_projector_vectors.json) are the ones shared by aib and acb: PROJ's tmerc
and UTM (pyproj 3.3.0, PROJ 8.2.1), independent of any bridge's code; copied from acb 644b9b84
(src/acb_bridge/tests/data)."""

import json
import math
from pathlib import Path

import pytest

from scensim_agent.adapters import gnss_projector as G

VECTORS = Path(__file__).parent / "data" / "gnss_projector_vectors.json"


def _projector(p):
    o = p.get("map_origin")
    return G.Projector.from_fields(
        p["projector_type"],
        None if o is None else (o["latitude"], o["longitude"], o.get("altitude", 0.0)),
        p.get("scale_factor"), p.get("mgrs_grid"))


def test_every_shared_vector_projects_within_a_centimetre():
    v = json.loads(VECTORS.read_text())
    worst = (0.0, "")
    for case in v["cases"]:
        p = _projector(case["projector"])
        for pt in case["points"]:
            x, y, _ = p.to_map(pt["lat"], pt["lon"], 0.0)
            d = math.hypot(x - pt["x"], y - pt["y"])
            if d > worst[0]:
                worst = (d, f"{case['name']} ({pt['x']}, {pt['y']})")
    assert worst[0] <= v["tolerance_m"], worst


def test_inverse_round_trips_within_a_millimetre():
    for p in (G.CARLA_DEFAULT, G.Projector.from_fields("TransverseMercator", (36.0, 140.0, 5.0),
                                                       None, None),
              G.Projector.from_fields("MGRS", None, None, "51RUH")):
        for x, y, z in ((0.0, 0.0, 0.0), (190.8, -130.1, 1.5), (-2500.0, 4100.0, -3.0)):
            lat, lon, alt = p.from_map(x, y, z)
            bx, by, bz = p.to_map(lat, lon, alt)
            assert math.hypot(bx - x, by - y) < 1e-3 and abs(bz - z) < 1e-9, (p, x, y)


def test_town01_file_reads_as_tm_at_zero_with_its_scale(tmp_path):
    (tmp_path / "map_projector_info.yaml").write_text(
        "projector_type: TransverseMercator\nvertical_datum: WGS84\nmap_origin:\n"
        "  latitude: 0.0\n  longitude: 0.0\n  altitude: 0.0\nscale_factor: 1.0\n")
    p = G.Projector.from_map_dir(tmp_path)
    assert (p.kind, p.lat0, p.lon0, p.alt0, p.k0) == ("TransverseMercator", 0.0, 0.0, 0.0, 1.0)


def test_a_file_without_scale_factor_takes_the_loaders_default(tmp_path):
    (tmp_path / "map_projector_info.yaml").write_text(
        "projector_type: TransverseMercator\nmap_origin:\n  latitude: 36.0\n  longitude: 140.0\n")
    assert G.Projector.from_map_dir(tmp_path).k0 == 0.9996


def test_an_mgrs_file_reads_its_square(tmp_path):
    (tmp_path / "map_projector_info.yaml").write_text(
        "projector_type: MGRS\nvertical_datum: WGS84\nmgrs_grid: 51RUH\n")
    p = G.Projector.from_map_dir(tmp_path)
    assert (p.kind, p.zone, p.north, p.e0, p.n0) == ("MGRS", 51, True, 300000.0, 2700000.0)


def test_no_map_or_no_file_is_carlas_default(tmp_path):
    assert G.Projector.from_map_dir("") == G.CARLA_DEFAULT
    assert G.Projector.from_map_dir(tmp_path) == G.CARLA_DEFAULT
    (tmp_path / "map_projector_info.yaml").write_text("vertical_datum: WGS84\n")
    assert G.Projector.from_map_dir(tmp_path) == G.CARLA_DEFAULT


@pytest.mark.parametrize("kind", ["Local", "local", "LocalCartesian", "LocalCartesianUTM"])
def test_a_local_map_refuses_a_gnss_pose(tmp_path, kind):
    (tmp_path / "map_projector_info.yaml").write_text(f"projector_type: {kind}\n")
    with pytest.raises(G.ProjectorError) as e:
        G.Projector.from_map_dir(tmp_path)
    assert str(e.value) == (
        f"{tmp_path}: the map's projector_type is {kind}: a GNSS fix has no map position "
        "through it, so the simple pilot cannot localise on this map (pose_source: sensors)")


def test_unknown_projector_and_bad_grid_are_refused(tmp_path):
    with pytest.raises(G.ProjectorError, match="Mercator"):
        G.Projector.from_fields("Mercator", None, None, None)
    with pytest.raises(G.ProjectorError, match="51R"):
        G.Projector.from_fields("MGRS", None, None, "51R")
    with pytest.raises(G.ProjectorError, match="map_origin"):
        G.Projector.from_fields("TransverseMercator", None, None, None)
