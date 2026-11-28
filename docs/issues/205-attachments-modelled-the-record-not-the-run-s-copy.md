# 205: a run's attachments modelled the record's scenario, not the copy the run plays, nor its record

**Status:** fixed in code and tests: the scenario in f1f46b71, the record in fdcd81eb (092 E1b
row 2; 133, 2026-11-28). **Severity:**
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

## The second half: the record never reached them either

With the scenario fixed, record 0's walker still rejected on seats. Replayed offline on that
run's own gap trace, the model accepted (gap 1.22 s, U -3.84, threshold -4.53, the batch's).
The live runner had built its models before the record existed:
- `scensim.behaviour.seats.record_of` reads the run's `sample.json`;
- `scensim run` writes `sample.json` when the run ends (at 14:25:25, the walker runner started at
  14:24:49);
- so the runner fell back to `{"seeds": {"scenario": <run seed>}}`. That is another walker seed,
  so another draw: threshold -2.34. It rejected at the same gap and U.

The offline replay with that fallback reproduces the live events frame for frame (appear,
reject, go_after). Every sampled replay with a seats model has drawn its own walker this way,
243's K11c replay among them.

Fix: `env_for(..., sample=spec.sample)` sets `SCENSIM_SAMPLE`, the run's record, and
`record_of` prefers it over `sample.json`. Tests:
- `test_behaviour_seats.py`: the record comes from the environment before sample.json exists;
- `test_attachments.py`: the variable is set for a sampled run and absent otherwise;
- `test_preroll.py`: an AST guard that run.py passes `sample=spec.sample`.
