"""#114: an Autoware engine its TensorRT check accepts but the loaded runtime cannot read.

Autoware 1.5.0's autoware_tensorrt_common accepts a cached engine whose plan names the TensorRT
it was compiled against (SCENSIM_TENSORRT_VERSION) and then deserializes it with whatever
runtime the loader picked; when that is another version the load fails and nothing rebuilds.
The recipes refuse that case before starting (the user's ruling, 2026-12-05), naming the
engine, both versions and the fix, and touch no file. Fake plans: the header's bytes 24-26
are the version (autoware_tensorrt_common's TRT_MAJOR_IDX..TRT_PATCH_IDX)."""
import re
import subprocess as sp
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT / "scripts" / "autoware_tensorrt.bash"
ENV = ROOT / "src" / "scensim" / "scensim" / "autoware_env.bash"


def plan(path: Path, version=(10, 8, 0), size=64):
    path.parent.mkdir(parents=True, exist_ok=True)
    b = bytearray(size)
    if size > 26:
        b[24:27] = bytes(version)
    path.write_bytes(bytes(b))
    return path


def check(data: Path, runtime: str):
    return sp.run(["bash", "-c", f'source "{LIB}"; scensim_tensorrt_engines_check "$1" "$2"',
                   "x", str(data), runtime], capture_output=True, text=True)


def test_a_plan_of_autowares_version_under_another_runtime_is_refused(tmp_path):
    e = plan(tmp_path / "data" / "lidar_centerpoint" / "pts_voxel_encoder_centerpoint.engine")
    before = e.read_bytes()
    r = check(tmp_path / "data", "10.9.0")
    assert r.returncode != 0
    for word in (str(e), "10.8.0", "10.9.0", "AUTOWARE_TENSORRT_LIB", "just setup-tensorrt"):
        assert word in r.stderr, (word, r.stderr)
    assert e.read_bytes() == before                      # nothing touched
    assert sorted(p.name for p in e.parent.iterdir()) == [e.name]


def test_every_such_engine_is_named(tmp_path):
    a = plan(tmp_path / "d" / "lidar_centerpoint" / "a.engine")
    b = plan(tmp_path / "d" / "tensorrt_yolox" / "b.engine")
    r = check(tmp_path / "d", "10.9.0")
    assert r.returncode != 0 and str(a) in r.stderr and str(b) in r.stderr


def test_an_engine_shorter_than_its_header_is_refused(tmp_path):
    e = plan(tmp_path / "d" / "lidar_centerpoint" / "short.engine", size=10)
    r = check(tmp_path / "d", "10.8.0")
    assert r.returncode != 0
    assert str(e) in r.stderr and "header" in r.stderr
    assert e.stat().st_size == 10


def test_the_cases_autoware_handles_itself_pass(tmp_path):
    d = tmp_path / "d" / "lidar_centerpoint"
    plan(d / "same.engine", (10, 8, 0))
    assert check(tmp_path / "d", "10.8.0").returncode == 0      # loads
    (d / "same.engine").unlink()
    plan(d / "other.engine", (10, 9, 0))
    for runtime in ("10.9.0", "10.8.0"):                        # Autoware rebuilds a plan not
        r = check(tmp_path / "d", runtime)                       # of its own version
        assert r.returncode == 0, r.stderr


def test_no_data_directory_passes(tmp_path):
    assert check(tmp_path / "none", "10.9.0").returncode == 0


def source(home: Path, runtime: str, trt_dir: str = ""):
    """scensim_tensorrt_source with the runtime probe stubbed, HOME at `home`."""
    return sp.run(["bash", "-c",
                   f'source "{LIB}"; rt="$1"; scensim_tensorrt_runtime_version() {{ echo "$rt"; }}; '
                   'scensim_tensorrt_source "$2"', "x", runtime, trt_dir],
                  capture_output=True, text=True, env={"HOME": str(home), "PATH": "/usr/bin:/bin"})


def test_the_source_step_refuses_with_the_hosts_tensorrt(tmp_path):
    plan(tmp_path / "autoware_data" / "lidar_centerpoint" / "x.engine")
    r = source(tmp_path, "10.9.0")
    assert r.returncode != 0
    assert "x.engine" in r.stderr


def test_the_source_step_passes_on_autowares_runtime(tmp_path):
    plan(tmp_path / "autoware_data" / "lidar_centerpoint" / "x.engine")
    assert source(tmp_path, "10.8.0").returncode == 0


def test_no_runtime_found_leaves_it_to_autoware(tmp_path):
    plan(tmp_path / "autoware_data" / "lidar_centerpoint" / "x.engine")
    assert source(tmp_path, "").returncode == 0


def test_the_warning_no_longer_promises_a_rebuild():
    text = LIB.read_text()
    assert "rebuild their engines at every start" not in text
    assert "engines rebuilt per start" not in text


def test_the_probe_names_a_version_or_nothing():
    r = sp.run(["bash", "-c", f'source "{LIB}"; scensim_tensorrt_runtime_version'],
               capture_output=True, text=True)
    assert r.returncode == 0
    assert re.fullmatch(r"(\d+\.\d+\.\d+)?", r.stdout.strip()), r.stdout


def test_the_pilot_environment_stops_when_the_check_refuses(tmp_path):
    ws = tmp_path / "ws"
    (ws / "scripts").mkdir(parents=True)
    (ws / "install").mkdir()
    (ws / "install" / "setup.bash").write_text("")
    (ws / "scripts" / "autoware_overlay.bash").write_text("scensim_autoware_overlay_source() { :; }\n")
    (ws / "scripts" / "autoware_tensorrt.bash").write_text(
        "scensim_tensorrt_source() { echo refused >&2; return 1; }\n")
    setup = tmp_path / "aw.bash"
    setup.write_text("")
    marker = tmp_path / "ran"
    r = sp.run(["bash", str(ENV), str(ws), str(setup), "", "false", "", "/trt", "--",
                "touch", str(marker)], capture_output=True, text=True)
    assert r.returncode != 0
    assert not marker.exists()


def data_path(*args):
    return sp.run(["bash", "-c", f'source "{LIB}"; scensim_tensorrt_data_path "$@"', "x", *args],
                  capture_output=True, text=True, env={"HOME": "/h", "PATH": "/usr/bin:/bin"}
                  ).stdout.strip()


def test_the_data_directory_is_the_recipes_data_path_else_autowares_default():
    assert data_path() == "/h/autoware_data"
    assert data_path("map_path:=/m", "data_path:=/d") == "/d"
    assert data_path("data_path:=/a", "rviz:=true", "data_path:=/b") == "/b"   # the last, as a launch


def test_the_source_step_checks_the_data_directory_it_is_given(tmp_path):
    plan(tmp_path / "given" / "lidar_centerpoint" / "x.engine")
    r = sp.run(["bash", "-c", f'source "{LIB}"; scensim_tensorrt_runtime_version() {{ echo 10.9.0; }}; '
                'scensim_tensorrt_source "" "$1"', "x", str(tmp_path / "given")],
               capture_output=True, text=True, env={"HOME": str(tmp_path), "PATH": "/usr/bin:/bin"})
    assert r.returncode != 0 and "x.engine" in r.stderr
    # the default directory, empty here, is not what was checked
    assert str(tmp_path / "autoware_data") not in r.stderr


def test_a_pilots_environment_checks_the_data_path_its_command_hands_autoware():
    """autoware_env.bash passes the pilot's command (its arguments after --) to the data path
    (scensim_tensorrt_data_path's behaviour is tested above)."""
    assert 'scensim_tensorrt_data_path "$@"' in ENV.read_text()
