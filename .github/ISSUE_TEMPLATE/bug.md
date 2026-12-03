---
name: Bug
about: A defect, a limitation or a test gap, with what was seen and what counts as fixed
title: ""
labels: C-bug
assignees: ""
---

<!--
Add an area label (A-...) and a priority (P-high, P-medium, P-low). For a limitation or a test
gap, change C-bug to C-limitation or C-test-gap. Diagnoses, measurements and results go in
comments, one per finding, not in this body; a design decision moves to docs/design/ and is
linked from here. The assignee owns the issue.
-->

## The defect

<!-- What is wrong, in a sentence or two. Name the component, file and line where known. -->

## How it was seen

<!-- The run, gate, test or command that showed it: the commit (full sha), the host, the
command, and the error or numbers exactly as printed. A log too long to paste goes on the NAS,
named here with its sha256. -->

## Expected

<!-- What should have happened instead, and on what evidence (the reference, the
specification, SSv2's own code). -->

## Acceptance

<!-- What closes this issue: the test that fails now and must pass, the measurement and its
threshold, or the behaviour to be shown. -->
