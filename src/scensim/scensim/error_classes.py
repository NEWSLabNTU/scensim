"""The error reason table and its classifier (testing framework step 3;
docs/design/testing-framework.md sections 2.4 and 3).

An errored run is one of three classes:

- ``pilot``: the pilot under test failed (its stack never ready, lost, or refusing the run's
  commands); counted as a failure of the claim;
- ``harness``: the simulator, the bridge, SSv2 or another entity's pilot failed; excluded and
  replaced by a fresh draw, within the claim's harness cap;
- ``unattributed``: no rule names the cause; counted as a failure.

The table (``error_classes.yaml``, versioned) is a list of rules ``{match: <regex>, class}``,
searched in order on the result's ``reason``, then on ``error.message``; the first match wins,
and a run no rule matches is ``unattributed``. Before the table, a "pilot <entity> ..." message
(results.py gives it ``error.kind: pilot`` whatever the entity) is ``pilot`` only for the
entity under test and ``harness`` for any other: an NPC's pilot is part of the harness.
"""
import re
from dataclasses import dataclass
from pathlib import Path

import yaml

CLASSES = ("pilot", "harness", "unattributed")
VERSION = 2
ERROR = "error"

# "pilot <entity> ..." as results.py's runner writes it: "pilot lead is not coming up: ...",
# "pilot ego: its reset failed: ..."
_PILOT = re.compile(r"^pilot (?P<entity>[^\s:]+)[:\s]")


class TableError(ValueError):
    pass


@dataclass(frozen=True)
class Table:
    version: int
    rules: tuple            # ((compiled regex, class), ...), in the file's order


def load_table(path) -> Table:
    """The reason table at `path`; a wrong version, an unknown class, a missing or bad regex
    is refused by name."""
    path = Path(path)
    doc = yaml.safe_load(path.read_text()) or {}
    if not isinstance(doc, dict) or "version" not in doc:
        raise TableError(f"{path}: no version (this classifier reads version {VERSION})")
    if doc["version"] != VERSION:
        raise TableError(f"{path}: version {doc['version']} (this classifier reads version "
                         f"{VERSION})")
    rules = []
    for i, r in enumerate(doc.get("rules") or []):
        where = f"{path}: rule {i + 1}"
        if not isinstance(r, dict) or not isinstance(r.get("match"), str) or not r["match"]:
            raise TableError(f"{where}: no match (a regex on the reason or error.message)")
        if r.get("class") not in CLASSES:
            raise TableError(f"{where}: class {r.get('class')!r} is not one of "
                             f"{', '.join(CLASSES)}")
        try:
            rx = re.compile(r["match"])
        except re.error as e:
            raise TableError(f"{where}: match {r['match']!r} is not a regex ({e})") from None
        rules.append((rx, r["class"]))
    return Table(VERSION, tuple(rules))


def classify(result: dict, table: Table, ego: str):
    """`pilot`, `harness` or `unattributed` for an errored run, None for any other. `ego` is
    the entity whose pilot is under test."""
    if result.get("verdict") != ERROR:
        return None
    reason = result.get("reason") or ""
    message = (result.get("error") or {}).get("message") or ""
    for text in (message, reason):
        m = _PILOT.match(text)
        if m:
            return "pilot" if m.group("entity") == ego else "harness"
    for text in (reason, message):
        for rx, cls in table.rules:
            if text and rx.search(text):
                return cls
    return "unattributed"
