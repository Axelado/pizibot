# IVV - Integration, Verification, Validation

Verification approach for the Pizibot software: a requirements baseline, traced
test cases, a generated coverage matrix and a qualification gate in continuous
integration.

## Why

On this project the most expensive defects were never compilation errors. They
were **configuration inconsistencies between components**: a wheel separation
differing between the URDF model and the controller, a costmap range larger
than the physical LiDAR range, a velocity setpoint beyond what the drivetrain
can deliver. Nothing crashes; the robot simply behaves badly, and diagnosis
takes hours.

This folder automates the detection of that class of defect.

## Layout

```
ivv/
  requirements/requirements.yaml   Requirements baseline (single source of truth)
  test_plan.md                     Test strategy, levels, acceptance criteria
  tests/                           Test cases, traced with @pytest.mark.req
  tools/trace_matrix.py            Coverage matrix + qualification gate
  anomalies/                       Anomaly reports (ANO-TEMPLATE.md as a model)
  reports/                         Generated: trace-<env>.json, traceability.md/.csv

setup.cfg                          Static analysis ruleset (repository root)
```

## Usage

```bash
# Configuration verification campaign (no ROS required)
pip install -r ivv/requirements-test.txt
python -m pytest ivv/tests -ra

# Full campaign, including URDF model validation
source /opt/ros/jazzy/setup.bash
source install/setup.bash
IVV_ENV=ros python -m pytest ivv/tests -ra

# Traceability matrix and qualification gate
python ivv/tools/trace_matrix.py --gate
```

## Current state

| Indicator | Value |
|---|---|
| Requirements in baseline | 24 |
| Requirements verified by automated test | 21 |
| Test cases | 50 |
| Automated coverage rate | 100 % |
| Anomalies detected | 5 (`ANO-001`, `ANO-004`, `ANO-005` fixed; `ANO-002`, `ANO-003` pending a decision) |

Full matrix: [`reports/traceability.md`](reports/traceability.md).

## Adding a requirement

1. Declare the requirement in `requirements/requirements.yaml` with a
   `REQ-<SS>-<NNN>` identifier and a verification method.
2. If the method is `Test`, write the matching case in `tests/` and mark it with
   `@pytest.mark.req("REQ-<SS>-<NNN>")`.
3. Run `python ivv/tools/trace_matrix.py --gate`.

Without step 2 the qualification gate fails: a testable requirement cannot enter
the baseline without an associated verification.

## Continuous integration

`.github/workflows/ivv.yml`, triggered on every `push` and `pull request`:

| Job | Environment | Role |
|---|---|---|
| `static-analysis` | bare Ubuntu runner | Coding rules: flake8 (Python) and cppcheck (C++) |
| `configuration-verification` | bare Ubuntu runner | Consistency of the configuration artifacts |
| `model-validation` | `ros:jazzy-ros-base` container | URDF expansion and validation (both targets) |
| `qualification` | bare Ubuntu runner | Campaign aggregation, matrix, gate |

The coverage matrix is published in each run summary and uploaded as an
artifact.
