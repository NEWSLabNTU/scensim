"""Issue 88's diagnostic (branch diag-88-runner-cpu only, never merged): test_policy_export's
Export class in a fresh process, its tensors kept. Prints one line per attempt; on a miss
(>= 1e-5) saves the checkpoint's state, the observations, the reference and both outputs."""
import sys, tempfile
from pathlib import Path
import numpy as np
import torch
T = Path("src/scensim_batch/test").resolve()
sys.path.insert(0, str(T))
import test_policy_export as tp
from scensim_batch import policy_export as PE
k, out = sys.argv[1], Path(sys.argv[2])
d = Path(tempfile.mkdtemp())
sd = tp.stand_in_checkpoint(d / "model_1499.pt")
x = tp.observations(sd)
ref = tp.reference(sd, x.astype(np.float64))
a = PE.load_actor(d / "model_1499.pt")
with torch.no_grad():
    y1 = a(torch.from_numpy(x)).numpy()
PE.export(d / "model_1499.pt", d / "p.pt", fmt="torchscript")
with torch.no_grad():
    y2 = torch.jit.load(str(d / "p.pt"))(torch.from_numpy(x)).numpy()
# the reference again without BLAS (einsum's own loops), to tell a wrong reference from a
# wrong actor
def ref_noblas(sd, x):
    g = lambda key: sd[key].double().numpy()
    h = (x - g("obs_normalizer._mean")) / (g("obs_normalizer._std") + 1e-2)
    n = sum(1 for key in sd if key.startswith("mlp.") and key.endswith(".weight"))
    for i in range(n):
        h = np.einsum("nk,mk->nm", h, g(f"mlp.{2 * i}.weight"), optimize=False) + g(f"mlp.{2 * i}.bias")
        if i < n - 1:
            h = np.where(h > 0, h, np.expm1(np.minimum(h, 0)))
    return h
r2 = ref_noblas(sd, x.astype(np.float64))
e1, e2 = float(np.abs(y1 - ref).max()), float(np.abs(y2 - ref).max())
er = float(np.abs(ref - r2).max())
ea = float(np.abs(y1 - r2).max())
miss = max(e1, e2) >= tp.TOL
print(f"attempt {k}: actor-ref {e1:.3g} ts-ref {e2:.3g} ref-vs-noblas {er:.3g} "
      f"actor-vs-noblas {ea:.3g} {'MISS' if miss else 'ok'}", flush=True)
if miss or er >= tp.TOL:
    out.mkdir(parents=True, exist_ok=True)
    np.savez(out / f"miss_{k}.npz", x=x, ref=ref, ref_noblas=r2, actor=y1, ts=y2,
             **{key.replace(".", "_"): v.double().numpy() for key, v in sd.items() if v.dim()})
