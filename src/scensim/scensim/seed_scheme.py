"""How run k of a suite (or of ``--seed S --repeat n``) gets its seed from the base seed S (#48).

- ``plus-k``: S + k. Every run before #48, and ``--seeds A-B`` (the seeds the user names).
  Two suites whose base seeds differ by less than their repetition count share runs.
- ``seedseq-v1``, the default (the user's ruling, 2026-12-04): run 0 keeps S; run k >= 1 gets
  the first 32-bit word of numpy's ``SeedSequence(S, spawn_key=(k,))``, masked to 31 bits so
  that every consumer taking a signed 32-bit int accepts it. S must be >= 0.

A run's result names its scheme (``scenario.seed_scheme``); one that names none is a plus-k
run. SeedSequence is computed here as numpy does (numpy/random/bit_generator.pyx, stable since
numpy 1.17), so scensim needs no numpy; test_seed_scheme.py holds the two equal.
"""

SCHEMES = ("plus-k", "seedseq-v1")
DEFAULT = "seedseq-v1"
LEGACY = "plus-k"   # the scheme of a result that names none

_M32 = 0xFFFFFFFF
_POOL = 4
_INIT_A, _MULT_A = 0x43B0D7E5, 0x931E8875
_INIT_B, _MULT_B = 0x8B51F9DD, 0x58F38DED
_MIX_L, _MIX_R = 0xCA01F9DD, 0x4973F715


def _words(n: int) -> list:
    """A non-negative int as 32-bit words, least significant first ([0] for 0)."""
    out = []
    while True:
        out.append(n & _M32)
        n >>= 32
        if not n:
            return out


def _seedseq_word(entropy: int, spawn_key: tuple) -> int:
    run = _words(entropy)
    spawn = [w for k in spawn_key for w in _words(k)]
    if spawn and len(run) < _POOL:
        run = run + [0] * (_POOL - len(run))
    data = run + spawn
    const = _INIT_A

    def hashmix(v):
        nonlocal const
        v = (v ^ const) & _M32
        const = (const * _MULT_A) & _M32
        v = (v * const) & _M32
        return v ^ (v >> 16)

    def mix(x, y):
        r = (_MIX_L * x - _MIX_R * y) & _M32
        return r ^ (r >> 16)

    pool = [hashmix(data[i] if i < len(data) else 0) for i in range(_POOL)]
    for src in range(_POOL):
        for dst in range(_POOL):
            if src != dst:
                pool[dst] = mix(pool[dst], hashmix(pool[src]))
    for src in range(_POOL, len(data)):
        for dst in range(_POOL):
            pool[dst] = mix(pool[dst], hashmix(data[src]))
    # generate_state(1, uint32): the first word
    v = pool[0] ^ _INIT_B
    v = (v * ((_INIT_B * _MULT_B) & _M32)) & _M32
    return v ^ (v >> 16)


def derive(base, k: int, scheme: str):
    """Run k's seed from the base seed under ``scheme``; None when there is no base seed."""
    if base is None:
        return None
    if scheme == "plus-k":
        return base + k
    if scheme != "seedseq-v1":
        raise ValueError(f"seed scheme {scheme!r}: one of {', '.join(SCHEMES)}")
    if base < 0:
        raise ValueError(f"seed {base}: seedseq-v1 takes a seed >= 0")
    return base if k == 0 else _seedseq_word(base, (k,)) & 0x7FFFFFFF
