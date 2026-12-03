"""A pytest plugin: `-p scripts.pytest_shard --shard=<i>/<n>` runs every n-th collected test,
from the i-th (1-based), in collection order, and deselects the rest.

CI's queue lane runs src/scensim/test in n jobs this way (`just test only:=scensim
shard:=<i>/<n>`; .github/workflows/ci.yml). Every test lands in exactly one shard, with no list
to keep: a new test is in one at once. Taking every n-th test, rather than whole files, spreads
a slow file's tests (test_run.py's paced runs) over all the shards."""
import re

import pytest


def pytest_addoption(parser):
    parser.addoption("--shard", default=None, metavar="I/N",
                     help="run every N-th collected test, from the I-th (1-based)")


def parse(text):
    m = re.fullmatch(r"(\d+)/(\d+)", text or "")
    if not m or not 1 <= int(m.group(1)) <= int(m.group(2)):
        raise pytest.UsageError(f"--shard={text}: want I/N with 1 <= I <= N")
    return int(m.group(1)), int(m.group(2))


def pick(items, i, n):
    """The shard's items and the rest, in their order."""
    keep = [t for k, t in enumerate(items) if k % n == i - 1]
    drop = [t for k, t in enumerate(items) if k % n != i - 1]
    return keep, drop


def pytest_collection_modifyitems(config, items):
    text = config.getoption("--shard")
    if text is None:
        return
    i, n = parse(text)
    keep, drop = pick(items, i, n)
    if drop:
        config.hook.pytest_deselected(items=drop)
    items[:] = keep


def pytest_report_header(config):
    text = config.getoption("--shard")
    return f"shard {text}" if text else None
