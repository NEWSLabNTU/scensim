---
name: Measurement
about: A question answered by a run, with its predictions fixed before the run
title: ""
labels: C-measurement
assignees: ""
---

<!--
Add an area label (A-...) and a priority. The question and the method go in this body. The
predictions go in a comment posted before the run, never edited after it; the results and
their scoring go in later comments, one per event.
-->

## The question

<!-- What the run is to decide, in one or two sentences, and why it matters now. -->

## Method

<!-- The scenarios or tests, the commits (full shas), the host and its GPU state, the number of
runs, and the statistic each prediction is scored on. -->

## Predictions

<!-- Post the predictions as a comment before the first run: each one stated so that the result
can be scored strictly as written, the statistic named. Put the file on the NAS and give its
path and sha256 in that comment:

    NAS: autoveh/logs/<campaign>/<file>
    sha256: <64 hex>

Link that comment here once posted. -->

## Results

<!-- Link the comments that report the runs and the one that scores the predictions. Raw data
stays on the NAS, by path and sha256. -->
