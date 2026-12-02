"""scripts/carla_up.sh's CARLA check (issue 253), with stubs and no CARLA: the real script in a
scratch tree whose carla_health.py, stack_up.bash, `just`, `systemctl` and `python3` are stubs
that record what they were asked."""
import os
import shutil
import subprocess
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
IMPORT_LINE = "[carla-health] cannot import the carla module: No module named 'carla'"
NO_ANSWER = ("[carla-health] no answer from localhost:2000 (RuntimeError). "
             "Start it with `just carla-start`.")
HEALTHY = "[carla-health] healthy: 0.9.16, Town01, synchronous, 174 actors"
UNHEALTHY = "[carla-health] asynchronous server would not list its actors (RuntimeError)"


def tree(tmp: Path, lines, client=None) -> Path:
    """A scratch repository root: carla_up.sh as it is, the stubs around it. The health stub
    prints `lines[k]` on its k-th call (the last one from then on), exit 0 for HEALTHY, else 1,
    and records its PYTHONPATH. The `python3` stub stands in for scensim's client lookup and
    prints `client` (nothing when None)."""
    root = tmp / "repo"
    (root / "scripts").mkdir(parents=True)
    shutil.copy(HERE / "carla_up.sh", root / "scripts" / "carla_up.sh")
    (root / "scripts" / "stack_up.bash").write_text(
        f'logs="{tmp}/logs"; mkdir -p "$logs"; want_ego=0\n'
        f'stack_up() {{ echo "stack_up $*" >> "{tmp}/calls"; }}\n')
    health = root / "src" / "autoware_carla_bridge" / "scripts" / "carla_health.py"
    health.parent.mkdir(parents=True)
    (tmp / "lines").write_text("\n".join(lines) + "\n")
    health.write_text(f"""#!/bin/bash
n=$(cat "{tmp}/n" 2>/dev/null || echo 0); echo $((n + 1)) > "{tmp}/n"
echo "health PYTHONPATH=${{PYTHONPATH:-}}" >> "{tmp}/calls"
line=$(sed -n "$((n + 1))p" "{tmp}/lines"); [ -n "$line" ] || line=$(tail -n 1 "{tmp}/lines")
echo "$line"
[[ "$line" == *healthy:* ]]
""")
    health.chmod(0o755)
    bin_ = tmp / "bin"
    bin_.mkdir()
    for name, body in {
        "just": f'echo "just $*" >> "{tmp}/calls"',
        "systemctl": "exit 3",
        "python3": (f'echo "python3 $*" >> "{tmp}/calls"; '
                    + (f'echo "{client}"' if client else "true")),
    }.items():
        (bin_ / name).write_text(f"#!/bin/bash\n{body}\n")
        (bin_ / name).chmod(0o755)
    return root


def run(tmp: Path, root: Path, **env):
    e = {"PATH": f"{tmp / 'bin'}:/usr/bin:/bin", "HOME": str(tmp), "CARLA_READY_TIMEOUT": "8",
         "SCENSIM_LOG_ROOT": str(tmp / "logs")}
    e.update(env)
    t = time.monotonic()
    p = subprocess.run(["bash", str(root / "scripts" / "carla_up.sh"), str(tmp / "map")],
                       env=e, capture_output=True, text=True, timeout=60)
    calls = (tmp / "calls").read_text().splitlines() if (tmp / "calls").exists() else []
    return p, calls, time.monotonic() - t


def test_a_missing_carla_module_is_refused_at_once_with_the_checks_line(tmp_path):
    p, calls, took = run(tmp_path, tree(tmp_path, [IMPORT_LINE]))
    assert p.returncode != 0
    assert IMPORT_LINE in p.stderr, p.stderr
    assert not any(c.startswith(("just", "stack_up")) for c in calls), calls
    assert took < 4, f"waited {took:.1f} s"


def test_no_answer_starts_carla_and_waits_for_it(tmp_path):
    p, calls, _ = run(tmp_path, tree(tmp_path, [NO_ANSWER, NO_ANSWER, HEALTHY]))
    assert p.returncode == 0, p.stderr
    assert "just carla-start" in calls
    assert calls[-1].startswith("stack_up carla")


def test_a_carla_that_answers_unhealthy_is_refused_not_started_again(tmp_path):
    """A server holds the port: a second start on it crashes (CLAUDE.md), so only "no answer"
    starts CARLA; anything else is refused with the check's line."""
    p, calls, took = run(tmp_path, tree(tmp_path, [UNHEALTHY]))
    assert p.returncode != 0
    assert UNHEALTHY in p.stderr, p.stderr
    assert not any(c.startswith(("just", "stack_up")) for c in calls), calls
    assert took < 4


def test_a_missing_module_after_the_start_is_refused_too(tmp_path):
    p, calls, took = run(tmp_path, tree(tmp_path, [NO_ANSWER, IMPORT_LINE]))
    assert p.returncode != 0 and IMPORT_LINE in p.stderr, p.stderr
    assert "just carla-start" in calls and not any(c.startswith("stack_up") for c in calls)
    assert took < 4


def test_the_check_runs_with_the_servers_client(tmp_path):
    """The server's own client (scensim's lookup, as simulator.python_client: CARLA_DIR's wheel
    unpacked) goes first on the check's PYTHONPATH, so a host needs no carla in python3."""
    client = tmp_path / "cache" / "carla-python" / "carla-0.9.16-cp310-cp310-manylinux_2_31_x86_64"
    p, calls, _ = run(tmp_path, tree(tmp_path, [HEALTHY], client=str(client)),
                      CARLA_DIR=str(tmp_path / "CARLA_0.9.16"), PYTHONPATH="/elsewhere")
    assert p.returncode == 0, p.stderr
    lookup = [c for c in calls if c.startswith("python3")]
    assert lookup and "scensim.simulator" in lookup[0]
    assert str(tmp_path / "CARLA_0.9.16") in lookup[0]
    assert f"health PYTHONPATH={client}:/elsewhere" in calls, calls


def test_a_given_client_is_used_without_a_lookup(tmp_path):
    """SCENSIM_CARLA_PYTHON (the stack's name for the unpacked client) wins: no lookup."""
    p, calls, _ = run(tmp_path, tree(tmp_path, [HEALTHY]), SCENSIM_CARLA_PYTHON="/opt/carla-py")
    assert p.returncode == 0, p.stderr
    assert not any(c.startswith("python3") for c in calls)
    assert "health PYTHONPATH=/opt/carla-py" in calls, calls
