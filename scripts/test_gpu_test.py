"""scripts/gpu_test.sh (issue 269): the CUDA-only tests, on a named GPU no other user holds."""
import os
import subprocess
from pathlib import Path

GPU_TEST = Path(__file__).resolve().parent / "gpu_test.sh"
UUIDS = "0, GPU-aaaa\n1, GPU-bbbb\n"


def stubs(tmp_path, apps):
    """An nvidia-smi that knows two GPUs and lists `apps` (pid, uuid), and a runner that records
    the GPU each suite saw."""
    smi = tmp_path / "nvidia-smi"
    smi.write_text("#!/bin/bash\n"
                   f"case \"$*\" in *--query-gpu*) printf '{UUIDS}' ;;\n"
                   f"*--query-compute-apps*) printf '{apps}' ;; esac\n")
    smi.chmod(0o755)
    seen = tmp_path / "seen.txt"
    run = tmp_path / "run"
    run.write_text(f"#!/bin/bash\necho \"$1 CUDA_VISIBLE_DEVICES=$CUDA_VISIBLE_DEVICES\" >> {seen}\n")
    run.chmod(0o755)
    return smi, run, seen


def gpu_test(tmp_path, *args, apps="", user=None):
    smi, run, seen = stubs(tmp_path, apps)
    env = dict(os.environ, GPU_TEST_SMI=str(smi), GPU_TEST_RUN=str(run))
    env.pop("CUDA_VISIBLE_DEVICES", None)
    if user:
        env["USER"] = user
    p = subprocess.run(["bash", str(GPU_TEST), *args], env=env, capture_output=True, text=True)
    return p, (seen.read_text().splitlines() if seen.exists() else [])


def test_a_free_gpu_runs_both_cuda_suites_on_it(tmp_path):
    p, seen = gpu_test(tmp_path, "1", apps=f"{os.getpid()}, GPU-bbbb\n")   # our own: fine
    assert p.returncode == 0, p.stderr
    assert seen == ["isaac CUDA_VISIBLE_DEVICES=1", "follower CUDA_VISIBLE_DEVICES=1"]


def test_a_gpu_another_user_holds_is_refused(tmp_path):
    # this process, seen by a gpu-test running as someone else; not pid 1, which in CI's
    # containers (--init --user 1001) is docker-init, owned by the test's own uid
    me = subprocess.run(["ps", "-o", "user=", "-p", str(os.getpid())], capture_output=True,
                        text=True).stdout.strip()
    p, seen = gpu_test(tmp_path, "1", apps=f"{os.getpid()}, GPU-bbbb\n", user="gpu-test-other")
    assert p.returncode == 3, p.stderr
    assert f"GPU 1 holds pid {os.getpid()} of {me}" in p.stderr and seen == []


def test_another_users_process_on_another_gpu_does_not_matter(tmp_path):
    p, seen = gpu_test(tmp_path, "0", apps=f"{os.getpid()}, GPU-bbbb\n", user="gpu-test-other")
    assert p.returncode == 0, p.stderr
    assert len(seen) == 2


def test_a_gpu_must_be_named_and_exist(tmp_path):
    for args in ((), ("",), ("-1",), ("x",), ("0,1",), ("2",)):
        p, seen = gpu_test(tmp_path, *args)
        assert p.returncode == 2 and seen == [], (args, p.stderr)


def test_just_gpu_test_runs_the_script_with_its_gpu():
    show = subprocess.run(["just", "--show", "gpu-test"], cwd=GPU_TEST.parent.parent,
                          capture_output=True, text=True)
    assert show.returncode == 0, show.stderr
    body = show.stdout.replace(" ", "")
    assert "gpu-testgpu:" in body and 'scripts/gpu_test.sh"{{gpu}}"' in body, show.stdout
