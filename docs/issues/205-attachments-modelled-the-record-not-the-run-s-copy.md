# 205: a run's attachments modelled the record's scenario, not the copy the run plays

**Status:** fixed in code and tests (f1f46b71, 092 E1b row 2; 133, 2026-11-28). **Severity:**
high for any run that writes its own scenario copy and has an attachment that reads the
scenario's geometry: its results are wrong and look plausible. **Found:** 2026-11-28, 139, by
the first 14-record seats column of K11c's replay under `--pre-roll shift`. That column was 0
of 14 failing, and the walker's own decisions showed it was an artefact.

## What happened

`scensim run` writes the run's own scenario copy (`<run_dir>/scenario.xosc`) for:
- a prop layout;
- zones;
- `--pre-roll` (092 E1b row 2).

SSv2 plays that copy. The run's attachments were given `SCENSIM_SCENARIO=spec.scenario`, the
record's original file (`run.py`, `attachmentsmod.env_for(..., scenario=spec.scenario)`).

`scensim.behaviour.seats` compiles its models' anchors from the file it is given, so the gap-
acceptance walker's kerb, far kerb and conflict point came from the original. Under `--pre-roll
shift` the copy moves the walker 24.6 to 38.1 m downstream, but the model's conflict point
stayed behind. At the decision the walker therefore saw the ego's time to its conflict point
3.71 to 4.02 s too long, about D / v. With the batch's own seeds and draws:
- in the batch, all 14 records accept at gaps of 0.85 to 1.93 s and make contact;
- on seats, all 14 rejected and waited for the ego to stop, so there was no contact.

The layout and zones copies had the same bug, but harmlessly so far: they add props and leave
the walker, kerb and conflict point where they are.

## The fix

The attachments get `scenario_file`, the file the run plays (the copy when there is one). The
attachment docstring already said this: "the scenario file the run plays". A test guards the
call: `test_preroll.py::test_attachments_get_the_scenario_the_run_plays` parses `run.py` and
requires every `env_for` call to pass `scenario=scenario_file`. It failed on the old line and
passes on the fix.

## Checks that would have caught it

- A replay's seats column should be compared with the batch per record on the model's own
  decision (gap, accept or reject), not only on the verdict. The 14-record table now carries
  the batch's and the seats' decision and entry TTC for each record.
- Any attachment that reads scenario geometry should name in its log which file it compiled.
