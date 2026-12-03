# 269: A gate uses a GPU beside another user's job

**Status:** fixed on branch `issue-269` (241, 2026-12-03); it lands with the next stack.
**Severity:** medium. A gate on a shared host opened a CUDA context on a GPU another user
was using, which the GPU rule forbids. **Found:** 2026-12-03, by 241, watching
`nvidia-smi --query-compute-apps` during a gate's Isaac lane.

## What happened

The gate of PR #10's head (dbc90117) on newslab-server-241 ran with
`CUDA_VISIBLE_DEVICES=1`, as the gate command every peer used said. During the Isaac lane
`nvidia-smi --query-compute-apps` listed pid 2251286, the gate's own
`python3 -m unittest discover -s src/scensim_batch/test`, on GPU1, which held two of another
user's processes. The gate was stopped. scensim_batch's tests import torch, and with a GPU
visible torch opens a CUDA context there. Every gate before it on 241 ran the same lane the
same way; only this one was watched.

## Cause

- `scripts/gate.sh` carried the caller's `CUDA_VISIBLE_DEVICES` into its `env -i`, so the
  standard command's `1` reached every step.
- It carried a key only when non-empty. `CUDA_VISIBLE_DEVICES=""` was therefore dropped,
  and `env -i` left every GPU visible (found by 139).
- The rule's premise, that a gate is a CPU job, held for the build and the Rust tests but
  not for the Python lanes that import torch.

## The fix

- `gate.sh` sets `CUDA_VISIBLE_DEVICES=-1` (no device) in every step itself, whatever the
  caller's value, and the gate line says `cpu-only` after the Isaac lane. `GATE_GPU=<n>` is
  the only way to a GPU (the line says `GPU <n>`); a `GATE_GPU` that names none is refused
  before the worktree exists.
- CPU is enough for a gate: the hosted queue lane runs scensim_batch on CPU and passes.
- The tests that need CUDA skip on the CPU and run with `just gpu-test <gpu>`
  (`scripts/gpu_test.sh`), in GPU queue order, never inside a gate. It refuses a GPU that
  holds another user's process (owner from `ps`), and a skip there fails it. They are:
  - `src/scensim_batch/test/test_device.py`: `DeviceResident`, `NoHostSync` (Isaac's
    Python);
  - `src/scensim/test/test_follower.py::test_torch_on_a_gpu_agrees_with_numpy`.

  `src/scensim_batch/test/test_resume_e2e.py` needs a GPU for minutes and stays opt-in
  (`SCENSIM_RESUME_E2E=1`), outside both.
- Tests: `scripts/test_gate.py` (CPU by default, an empty value, the caller's `1`,
  `GATE_GPU`, a bad `GATE_GPU`) and `scripts/test_gpu_test.py`.

## Confirmed

- The regate of dbc90117 with this `gate.sh` printed `cpu-only` in its line and passed
  (1426 Isaac-lane tests), with every GPU test skipping on the CPU. Its watch only sampled
  `nvidia-smi --query-compute-apps` while an Isaac-Python process was alive by name, twice,
  so it shows little.
- The gate of this branch's own head is watched from start to end, every 3 s, for any of
  its processes on a GPU: see the landing commit's gate line and 241's report to 133.
