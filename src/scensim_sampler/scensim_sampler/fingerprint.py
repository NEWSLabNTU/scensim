"""The host's BLAS fingerprint (issue 168): what decides the last bit of a BLAS-backed sum.

numpy hands np.dot to the BLAS library it loaded, and that library's kernel sets the summation
order: K11e's g1 sd differed by an ulp between Ubuntu's reference BLAS (118) and OpenBLAS 0.3.20
on its Prescott kernel (241), and one OpenBLAS build gave three answers by kernel (NAS
testing-framework/118/ulp-g1/FINDINGS.md). The search's own sums no longer go through BLAS
(math.fsum); what is left host-dependent (libm, numpy's CPU-dispatched loops, torch) is why a
search records this and warns when a later step runs on a host whose fingerprint differs.

The fingerprint: the BLAS library numpy mapped (its resolved path), its kind (OpenBLAS or not),
OpenBLAS's kernel and thread count when it is OpenBLAS, numpy's version, the CPU model and its
vector flags. scripts/blas_check.py (#88) checks that this BLAS multiplies right; this names it.
"""
import ctypes
import os

import numpy as np

KEYS = ("library", "kind", "openblas_core", "openblas_threads", "numpy", "cpu", "cpu_flags")
FLAGS = ("sse4_2", "avx", "avx2", "fma", "avx512f", "avx512dq", "avx512bw", "avx512vl")
_CACHE = None


def _mapped():
    np.dot(np.ones(4), np.ones(4))        # numpy loads its BLAS on first use
    seen = []
    try:
        for line in open("/proc/self/maps"):
            parts = line.split()
            if len(parts) < 6:
                continue
            name = os.path.basename(parts[-1])
            if "blas" in name and "cublas" not in name and parts[-1] not in seen:
                seen.append(parts[-1])
    except OSError:
        pass
    return seen


def _openblas(paths):
    for p in paths:
        try:
            lib = ctypes.CDLL(p)
        except OSError:
            continue
        for pre in ("", "scipy_"):
            for suf in ("", "64_"):
                core = getattr(lib, f"{pre}openblas_get_corename{suf}", None)
                if core is None:
                    continue
                core.restype = ctypes.c_char_p
                threads = getattr(lib, f"{pre}openblas_get_num_threads{suf}", None)
                n = None
                if threads is not None:
                    threads.restype = ctypes.c_int
                    n = int(threads())
                return p, (core() or b"").decode(), n
    return None


def _cpu():
    model, flags = "unknown", []
    try:
        for line in open("/proc/cpuinfo"):
            if line.startswith("model name") and model == "unknown":
                model = line.split(":", 1)[1].strip()
            elif line.startswith("flags"):
                have = set(line.split(":", 1)[1].split())
                flags = [f for f in FLAGS if f in have]
                break
    except OSError:
        pass
    return model, flags


def blas():
    """This process's fingerprint, a dict of KEYS (computed once)."""
    global _CACHE
    if _CACHE is None:
        paths = _mapped()
        ob = _openblas(paths)
        model, flags = _cpu()
        lib = ob[0] if ob else (paths[0] if paths else None)
        _CACHE = {"library": os.path.realpath(lib) if lib else None,
                  "kind": "OpenBLAS" if ob else ("other" if lib else "none found"),
                  "openblas_core": ob[1] if ob else None,
                  "openblas_threads": ob[2] if ob else None,
                  "numpy": np.__version__, "cpu": model, "cpu_flags": flags}
    return dict(_CACHE)


def text(fp):
    """One line for a record's sampler.env.blas."""
    lib = os.path.basename(fp["library"]) if fp.get("library") else "no BLAS"
    kern = (f", core {fp['openblas_core']}, {fp['openblas_threads']} threads"
            if fp.get("kind") == "OpenBLAS" else "")
    return (f"{lib} ({fp.get('kind')}{kern}); numpy {fp.get('numpy')}; {fp.get('cpu')} "
            f"[{','.join(fp.get('cpu_flags') or [])}]")


def differs(a, b):
    """The keys whose values differ between two fingerprints; [] when either is missing (a
    search started before issue 168 recorded none)."""
    if not a or not b:
        return []
    return [k for k in KEYS if a.get(k) != b.get(k)]
