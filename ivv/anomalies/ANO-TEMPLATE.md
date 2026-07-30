# ANO-XXX - <short title of the observation>

| Field | Value |
|---|---|
| **Identifier** | ANO-XXX |
| **Detection date** | YYYY-MM-DD |
| **Detected by** | automated campaign / simulation run / real robot run |
| **Affected requirement** | `REQ-XXX-NNN` |
| **Subsystem** | |
| **Component** | file or package path |
| **Criticality** | critical / major / minor |
| **Status** | open / under analysis / fixed / verified / rejected |
| **Detected in version** | requirements baseline |

## 1. Description

Factual observation: observed behaviour and expected behaviour, without
interpretation.

## 2. Raw observation

Test output, log, capture or measurement. Reproducible evidence.

## 3. Analysis

How the defect propagates through the chain, operational consequences, then the
**root cause** (not just the symptom).

## 4. Fix applied

Before / after table of the parameters, or description of the change, with the
rationale for the value chosen.

## 5. Post-fix verification

Test cases replayed and their outcome, state of the qualification gate.

## 6. Preventive action

Test case added or reinforced that would catch this defect again, and where it
runs in the continuous integration pipeline.

> Rule: an anomaly is only closed once the matching regression test has been
> added.
