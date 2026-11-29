"""Issue 212: a resumed training run continues its first run's draws (option 1).

rsl_rl's checkpoint holds the policy, the optimizer and the iteration, and nothing of the start
pool or the RNGs, so a resume with the same seed drew its first run's starts again from row 0.
Beside every ``model_N.pt`` rsl_rl saves, this writes ``model_N.scensim.json``:

    {"version": 1, "iteration": N,
     "pool": {"seed": s, "pool_seeding": v, "chunk": c, "next": r},
     "rng": {"python": ..., "numpy": ..., "torch": <base64>, "cuda": [<base64>, ...]}}

- ``next`` is the first pool row not yet taken: an unbroken run's next start.
- A resume (``--checkpoint model_N.pt``) reads it before Kit starts (this module imports only
  the standard library at load). ``resume_args`` adds ``env.pool_start_row``,
  ``env.pool_seed``, ``env.pool_seeding`` and ``env.resumed_from`` to the training script's
  arguments, and names the side file in ``SCENSIM_RESUME_STATE``. The hooked runner.load then
  restores the RNG states once the checkpoint is loaded. warp's RNG is not saved; the env
  re-seeds it.
- A checkpoint without a side file is refused by name, unless ``env.pool_start_row=<n>`` and
  ``env.pool_seeding=<v>`` are given by hand (the first run's starts.jsonl names every row
  taken, and its header the seeding: none for a run before issue 213, version 1); its RNGs then
  start from the seed.

No checkpoint holds the env's state, so at a resume every env starts a fresh episode and the
rollout storage is empty: a resume continues the draws, not the run.

install() hooks rsl_rl.runners.on_policy_runner.OnPolicyRunner's save and load when that
module is imported (train_leadbrake.py calls it); patch_runner(cls) hooks a class directly.
"""
import base64
import functools
import importlib.abc
import json
import os
import random
import re
import sys
import threading
from pathlib import Path

VERSION = 1
ENV_VAR = "SCENSIM_RESUME_STATE"
MODULE = "rsl_rl.runners.on_policy_runner"
MODEL = re.compile(r"^model_(\d+)\.pt$")


class ResumeError(ValueError):
    """A resume that cannot continue its first run's draws; the message names the fix."""


def side_path(checkpoint) -> Path:
    p = Path(checkpoint)
    return p.with_name(p.stem + ".scensim.json")


# --- the RNG states ---------------------------------------------------------------------------

def _b64(t) -> str:
    return base64.b64encode(bytes(t.cpu().numpy().tobytes())).decode("ascii")


def _tensor(text):
    import numpy as np
    import torch
    # np.frombuffer, not torch.frombuffer: the gate's system torch (1.8) has no frombuffer
    return torch.from_numpy(np.frombuffer(base64.b64decode(text), dtype=np.uint8).copy())


def capture_rng() -> dict:
    """python's, numpy's and torch's (CPU and every CUDA device's) RNG states, JSON-ready."""
    import numpy as np
    import torch
    v, internal, gauss = random.getstate()
    name, keys, pos, has_gauss, cached = np.random.get_state()
    cuda = [_b64(s) for s in torch.cuda.get_rng_state_all()] if torch.cuda.is_available() else []
    return {"python": [v, list(internal), gauss],
            "numpy": [name, [int(k) for k in keys], int(pos), int(has_gauss), float(cached)],
            "torch": _b64(torch.get_rng_state()), "cuda": cuda}


def restore_rng(state: dict) -> None:
    import numpy as np
    import torch
    v, internal, gauss = state["python"]
    random.setstate((v, tuple(internal), gauss))
    name, keys, pos, has_gauss, cached = state["numpy"]
    np.random.set_state((name, np.array(keys, dtype=np.uint32), pos, has_gauss, cached))
    torch.set_rng_state(_tensor(state["torch"]))
    if state.get("cuda") and torch.cuda.is_available():
        torch.cuda.set_rng_state_all([_tensor(s) for s in state["cuda"]])


# --- the side file ----------------------------------------------------------------------------

def write_side(checkpoint, pool, iteration) -> Path:
    """``model_N.scensim.json`` beside ``checkpoint``: the pool's place and the RNG states."""
    doc = {"version": VERSION, "iteration": int(iteration),
           "pool": {"seed": int(pool.seed), "pool_seeding": int(pool.seeding),
                    "chunk": int(pool.chunk), "next": int(pool.next)},
           "rng": capture_rng()}
    path = side_path(checkpoint)
    tmp = path.with_name(path.name + ".part")
    tmp.write_text(json.dumps(doc) + "\n")
    os.replace(tmp, path)
    return path


def read_side(path) -> dict:
    doc = json.loads(Path(path).read_text())
    if doc.get("version") != VERSION:
        raise ResumeError(f"{path}: side-file version {doc.get('version')!r}, not {VERSION}: "
                          "written by another scensim (issue 212)")
    return doc


# --- the training script's arguments ------------------------------------------------------------

def _checkpoint(argv):
    for i, a in enumerate(argv):
        if a == "--checkpoint" and i + 1 < len(argv):
            return argv[i + 1]
        if a.startswith("--checkpoint="):
            return a.split("=", 1)[1]
    return None


def _override(argv, key):
    for a in argv:
        if a.startswith(key + "="):
            return a.split("=", 1)[1]
    return None


def resume_args(argv):
    """``(argv, env)``: the training script's arguments with a resume's pool overrides added,
    and the environment its runner.load reads; unchanged without ``--checkpoint``."""
    argv = list(argv)
    ckpt = _checkpoint(argv)
    if ckpt is None:
        return argv, {}
    path = Path(ckpt)
    if not (MODEL.match(path.name) and path.is_file()):
        raise ResumeError(f"--checkpoint {ckpt}: resume from a model_<N>.pt file, so its draws "
                          "can continue from the side file beside it (issue 212)")
    side = side_path(path)
    by_hand = _override(argv, "env.pool_start_row")
    if by_hand is not None and not side.is_file():
        if _override(argv, "env.pool_seeding") is None:
            raise ResumeError(f"env.pool_start_row={by_hand} without {side.name}: name the "
                              "first run's seeding too, env.pool_seeding=1 for a run before "
                              "issue 213 (its starts.jsonl header has no pool_seeding) or 2, "
                              "so the resume draws the stream its first run drew")
        return argv + [f"env.resumed_from={path}"], {}
    if not side.is_file():
        raise ResumeError(f"{side.name}: no side file beside {path}, so the resume would draw "
                          "its first run's starts again from row 0 (issue 212). It is written "
                          "beside every checkpoint since the fix; for an older one, give the "
                          "first row its run had not taken, env.pool_start_row=<n> (the "
                          "first run's starts.jsonl rows up to that checkpoint)")
    doc = read_side(side)
    pool = doc["pool"]
    want = {"env.pool_start_row": pool["next"], "env.pool_seed": pool["seed"],
            "env.pool_seeding": pool["pool_seeding"]}
    for key, value in want.items():
        given = _override(argv, key)
        if given is not None and not given.strip().lstrip("-").isdigit():
            raise ResumeError(f"{key}={given}: an integer, as {side.name} has it ({value})")
        if given is not None and int(given) != int(value):
            raise ResumeError(f"{key}={given}: {side.name} continues the first run at "
                              f"{key}={value}; drop the argument to continue it")
    extra = [f"{k}={v}" for k, v in want.items() if _override(argv, k) is None]
    return argv + extra + [f"env.resumed_from={path}"], {ENV_VAR: str(side)}


def refuse_drift_resume(argv) -> None:
    """train_drift.py's resume (WheeledLab's train_rl.py: train.load_run, a checkpoint of it)
    would replay its first run's starts from row 0, and this fix does not reach WheeledLab's
    trainer: refuse it by name (133, 2026-11-29)."""
    for a in argv:
        key, _, value = a.partition("=")
        if key in ("train.load_run", "train.load_run_checkpoint") and \
                value.strip().lower() not in ("", "null", "none", "0"):
            raise ResumeError(f"{a}: a drift resume replays its first run's start sequence from "
                              "row 0 (issue 212); not handled for drift yet")


# --- the runner's hooks -----------------------------------------------------------------------

def _pool(runner):
    env = getattr(runner, "env", None)
    env = getattr(env, "unwrapped", env)
    return getattr(env, "pool", None)


def patch_runner(cls) -> None:
    """Hook ``cls.save`` (write the side file) and ``cls.load`` (restore the RNGs from the
    file ``SCENSIM_RESUME_STATE`` names), once."""
    if getattr(cls, "_scensim_resume", False):
        return
    save, load = cls.save, cls.load

    @functools.wraps(save)
    def saving(self, path, *a, **k):
        out = save(self, path, *a, **k)
        pool = _pool(self)
        if pool is not None:
            write_side(path, pool, getattr(self, "current_learning_iteration", 0))
        return out

    @functools.wraps(load)
    def loading(self, path, *a, **k):
        out = load(self, path, *a, **k)
        side = os.environ.get(ENV_VAR)
        if side:
            doc = read_side(side)
            restore_rng(doc["rng"])
            print(f"scensim: resumed {path}: the start pool from row {doc['pool']['next']}, "
                  f"the RNG states restored ({side})", file=sys.stderr)
        return out

    cls.save, cls.load = saving, loading
    cls._scensim_resume = True


class _Loader(importlib.abc.Loader):
    def __init__(self, inner):
        self.inner = inner

    def create_module(self, spec):
        return self.inner.create_module(spec)

    def exec_module(self, module):
        self.inner.exec_module(module)
        cls = getattr(module, "OnPolicyRunner", None)
        if isinstance(cls, type):
            patch_runner(cls)

    def __getattr__(self, name):
        return getattr(self.inner, name)


class _Finder(importlib.abc.MetaPathFinder):
    """Finds rsl_rl's runner module through the other finders and wraps its loader (as
    ppo_log's: a thread-local guard keeps two such hooks from asking each other forever)."""

    def __init__(self):
        self.busy = threading.local()

    def find_spec(self, name, path, target=None):
        if name != MODULE or getattr(self.busy, "on", False):
            return None
        self.busy.on = True
        try:
            for finder in sys.meta_path:
                if finder is self or not hasattr(finder, "find_spec"):
                    continue
                spec = finder.find_spec(name, path, target)
                if spec is not None:
                    if spec.loader is not None and hasattr(spec.loader, "exec_module"):
                        spec.loader = _Loader(spec.loader)
                    return spec
            return None
        finally:
            self.busy.on = False


_installed = False


def install() -> None:
    """Hook OnPolicyRunner when rsl_rl's runner module is imported (now, if it already is)."""
    global _installed
    if _installed:
        return
    _installed = True
    mod = sys.modules.get(MODULE)
    if mod is not None and isinstance(getattr(mod, "OnPolicyRunner", None), type):
        patch_runner(mod.OnPolicyRunner)
        return
    sys.meta_path.insert(0, _Finder())
