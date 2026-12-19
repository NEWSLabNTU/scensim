"""Issue 227: the batch's per-slot noise keys, one scheme for every sensor (fold-v1).

A slot's noise in an episode comes from a key derived from the run's seed, the noise's stream,
the slot and the episode. The four are folded one after another through splitmix64 (the GNSS
receiver's hash, scensim_batch.gnss), as JAX's ``fold_in`` folds data into a key:

    key = mix(mix(mix(mix(seed) ^ stream) ^ slot) ^ episode)

There is no ``seed + slot`` or bit-packing arithmetic (NumPy's guidance on parallel random
streams), so no two (seed, stream, slot, episode) share a key by construction and none
overflows. The keys are int64 tensors, the two's complement of the uint64 value.

A seed is an integer from 0 to 2^64 - 1; anything else (a negative or larger integer, a float,
a bool, a string, None) is refused, naming the value. Each run records its seed and this
scheme's id, ``SCHEME``, so a result says how its noise was drawn.
"""
import numbers

import torch

from .gnss import _signed, _splitmix

SCHEME = "fold-v1"
SEED_MAX = (1 << 64) - 1


def check_seed(seed):
    """The seed as an int, or ValueError naming it: an integer from 0 to 2^64 - 1."""
    if isinstance(seed, bool) or not isinstance(seed, numbers.Integral):
        raise ValueError(f"seed {seed!r}: an integer from 0 to 2^64 - 1, not "
                         f"{type(seed).__name__}")
    seed = int(seed)
    if not 0 <= seed <= SEED_MAX:
        raise ValueError(f"seed {seed!r}: an integer from 0 to 2^64 - 1")
    return seed


def record(seed):
    """What a run writes about its seeding: {"seed": ..., "seed_scheme": "fold-v1"}."""
    return {"seed": check_seed(seed), "seed_scheme": SCHEME}


def _i64(x):
    """An int or an int tensor as an int64 tensor (an int above 2^63 - 1 as its two's
    complement)."""
    if isinstance(x, torch.Tensor):
        return x.to(torch.int64)
    return torch.tensor(_signed(int(x) & SEED_MAX), dtype=torch.int64)


def slot_key(seed, slot, episode, stream):
    """The key of (seed, stream, slot, episode): an int64 tensor of slot's and episode's
    broadcast shape (a 0-d tensor for ints). `seed` is checked (check_seed); `slot` and
    `episode` are ints or int tensors, `stream` an int."""
    s = _i64(check_seed(seed))
    k = _splitmix(_splitmix(s) ^ _i64(stream))
    k = _splitmix(k ^ _i64(slot))
    return _splitmix(k ^ _i64(episode))


def generator_seed(key):
    """A torch.Generator seed from one key (an int64 element): its uint64 value."""
    return int(key) & SEED_MAX
