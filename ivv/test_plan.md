# IVV Test Plan - Pizibot

| | |
|---|---|
| **Project** | Pizibot (ROS 2 Jazzy autonomous mobile robot) |
| **Purpose** | Integration, verification and validation strategy for the embedded software |
| **Requirements baseline** | 1.0 |
| **Author** | Mathias-Axel NIATO |
| **Date** | 2026-07-27 |

---

## 1. Purpose and scope

This plan defines the verification and validation strategy for the Pizibot
software, and the acceptance criteria for a release.

**In scope**: robot model (URDF/xacro), differential controller configuration,
velocity source arbitration, navigation costmap layers, odometry/IMU fusion,
command safety guards.

**Out of scope**: ESP32 firmware (separate repository, verified on its own
side), web PWA interface, computer vision chain.

## 2. Position in the V-model

| Descending branch | Ascending branch | Current coverage |
|---|---|---|
| System specification | System validation | Demonstration (manual, sim + real robot) |
| Architecture design | Integration tests | Partial: automated cross-component consistency |
| Detailed design | Configuration and model tests | Automated in CI |

As a single-developer demonstrator, the verification effort was focused first on
**cross-component consistency**: it is the most expensive defect class observed
on this project (see anomaly history), because it produces neither a compilation
error nor a start-up error, only a silent behavioural degradation at runtime.

## 3. Test levels

### L0 - Static analysis (automated, bare host)

Automated inspection of the source code against coding rules, without executing
it. Verifies **coding rules**, not product requirements: findings therefore do
not appear in the requirement coverage matrix, and this level is an independent
merge barrier rather than part of the qualification gate.

Two tiers, configured in `setup.cfg`:

| Tier | Scope | Enforcement |
|---|---|---|
| Real defects | `flake8 --select=F,E9` (Python), `cppcheck --enable=warning` (C++) | Blocking |
| Coding style | full `flake8` ruleset | Reported only |

The split is deliberate. Turning a style rule into a blocking gate on a codebase
that predates it produces hundreds of findings at once and gets disabled within
a week. Only defects block; style debt is burned down incrementally.

Note on reproducibility: the blocking tier relies on pyflakes, always available,
so its result is identical everywhere. The style tier depends on which flake8
plugins are installed (the ROS 2 `ament_flake8` plugin set adds import-order and
docstring rules), so its count is indicative rather than absolute.

Target defect classes: undefined name, unused import or variable, dead code,
redefinition, C++ resource and portability warnings.

### L1 - Configuration verification (automated, bare host)

Checks that the configuration artifacts stay mutually consistent and consistent
with the mechanical model, which acts as the single source of truth.

- Requires no ROS 2 installation: runs in a few tens of milliseconds, on every
  `push`.
- Target defect classes: diverging duplicated parameter, setpoint outside the
  physical envelope, broken message chain, safety regression.

### L2 - Model validation (automated, ROS 2 container)

Expands the xacro model for both deployment targets (real robot and simulation)
and checks the integrity of the resulting kinematic tree.

- Requires `xacro`, `check_urdf` and a build of the description package.
- Target defect classes: model failing to generate, missing joint, hardware
  plugin instantiated on the wrong target.

### L2b - SIL dynamic verification (automated, ROS 2 container)

Drives the real `pizibot_hw_interface` component (Item A of `ICD-SERIAL-001`)
against `ivv/bench/esp32_sim.py`, a Python peer that implements the ICD over a
pseudo-terminal. No hardware attached: the component opens a real serial
device, in raw mode, at the real rates, and runs its real lifecycle.

Levels L0-L2 verify configuration and static structure. This is the only level
that verifies **dynamic behaviour** of a real component under a real (if
simulated) protocol exchange: activation, kinematics, saturation observed on
the wire rather than inferred from parameters, and the component's response to
a misbehaving peer (frozen, corrupted, or split telemetry).

- Requires a built `pizibot_description` and `pizibot_hw_interface`, and the
  ROS 2 tooling of L2.
- Target defect classes: dynamic saturation, encoder-to-radian conversion
  errors, malformed-frame handling, and any configuration item that is
  syntactically valid but has no observable effect (the class behind `ANO-002`
  and `ANO-003`).
- **Scope limit.** The bench exercises Item A only. `ANO-006` (no command
  watchdog) lives in Item B, the firmware, which this bench replaces with a
  simulator precisely so Item A can be tested without hardware. A fault
  injected into the simulator proves something about the simulator, not about
  the real firmware; verifying `ANO-006` itself needs the real board on a
  bench, not this one. See `test_f5_item_a_survives_a_silent_peer` for the
  boundary drawn explicitly in code.
- **Known residual flakiness.** Running many `sil`-marked cases against the
  same session-scoped bench in tight succession occasionally hits a DDS
  discovery hiccup or a stray subprocess overlap between cases (observed rate:
  roughly 1 in 12-13 combined runs during development, zero in isolation).
  Mitigated with retries in `echo_topic`, a settle delay between cases, and
  reading steady-state values rather than the first one observed, but not
  eliminated outright. A failure in this level should be re-run once before
  being treated as a real regression.

### L3 - System validation (manual, sim then real robot)

Scenarios played on the reference map, outside continuous integration.

| Procedure | Requirement | Acceptance criterion |
|---|---|---|
| TP-SYS-001 - Autonomous drive to a goal | `REQ-NAV-002` | Goal reached within 0.25 m, no collision |
| TP-SYS-002 - 10 m closed loop, drift measurement | `REQ-LOC-004` | Final position error below 0.20 m |
| TP-SYS-003 - Operator take-over during an autonomous drive | `REQ-MUX-001` | Control taken over in less than 0.5 s |

Mandatory execution order: **simulation first, real robot second**. A scenario
is only played on the real robot after it succeeds in simulation, the
arbitration configuration being identical on both targets (`REQ-MUX-002`).

## 4. Traceability

Every test case carries the `@pytest.mark.req("REQ-XXX-NNN")` marker. The
harness records the outcome of each case per requirement, and
`ivv/tools/trace_matrix.py` produces the bidirectional coverage matrix
(`ivv/reports/traceability.md` and `.csv`).

The matrix is regenerated on every run, so it cannot drift away from the code,
unlike a hand-maintained matrix.

## 5. Entry and exit criteria

**Campaign entry**: requirements baseline up to date, description package
building successfully.

**Exit / qualification gate** (`trace_matrix.py --gate`), passed if and only if:

1. no requirement with the `Test` method lacks a passing test case;
2. no test case is failing;
3. the baseline is well-formed (unique identifiers, mandatory fields filled,
   declared subsystems).

The gate is evaluated by the `qualification` job of the continuous integration
pipeline, as a merge barrier.

## 6. Anomaly management

Every detected anomaly is recorded in `ivv/anomalies/`, following the
`ANO-TEMPLATE.md` model: raw observation, impact analysis, root cause, fix,
post-fix verification, preventive action.

An anomaly is only closed once the test case that would have caught it has been
added or reinforced (regression test).

## 7. Environments

| Environment | Target | Usage |
|---|---|---|
| `host` | development machine / Ubuntu CI runner | Level L1 |
| `ros` | `ros:jazzy-ros-base` container | Levels L1 and L2 |
| Simulation | Gazebo Harmonic, reference map | Level L3 |
| Real robot | Raspberry Pi 5, ESP32, RPLIDAR A1M8 | Level L3 |

L1 and L2 campaigns each write a `trace-<env>.json` report. The matrix
aggregates them: a case skipped in one environment but passing in another counts
as covered, and a failure is never erased.

## 8. Known limitations

- Levels L1 and L2 verify **configuration** and the **model**, not runtime
  dynamic behaviour. A correctly configured component may still misbehave.
  Level L2b covers dynamic behaviour for Item A of `ICD-SERIAL-001`, but not
  for the rest of the system.
- Level L3 is not automated: it is not replayed on every change, and its outcome
  is not automatically recorded in the matrix.
- There is no Hardware-in-the-Loop bench. L2b is Software-in-the-Loop: it
  verifies the ROS-side hardware interface against a simulated firmware peer,
  not the real ESP32 board. `ANO-006`, which lives in the real firmware, is
  explicitly out of reach of the current automated levels; closing it needs a
  bench with the actual board, or manual verification on the real robot.
