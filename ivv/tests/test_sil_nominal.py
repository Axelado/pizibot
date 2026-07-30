"""SIL bench - nominal scenarios (N1-N5 of the P4 plan).

Drives the real `pizibot_hw_interface` component against the ESP32 simulator
(`ivv/bench/`), which implements `ICD-SERIAL-001`. No hardware attached: the
component opens a real pseudo-terminal, in raw mode, at the real rates.

These cases exercise the interface **dynamically**. Everywhere else in this
suite verifies configuration; this file verifies behaviour under a real
lifecycle and a real, if simulated, peer on the wire.
"""

from __future__ import annotations

import math
import time

import pytest

pytestmark = pytest.mark.sil


@pytest.mark.req("REQ-MDL-001")
def test_n1_activation_against_the_simulator(sil_bench):
    """N1: the component activates against a conformant peer.

    sil_bench itself only returns once `wait_until_active()` has read
    "Hardware activated" from the component's own log, per the isolation
    lesson of the phase-0 probe: never conclude from the wire alone.
    """
    assert "Hardware activated" in sil_bench.log_text()


@pytest.mark.req("REQ-ICD-003")
def test_n2_cmd_vel_becomes_wheel_vel(sil_bench, sim):
    """N2: /cmd_vel drives WHEEL_VEL through diff_drive_controller.

    Validates the kinematics diff_drive_controller applies before the
    component ever sees a command: v=0.2 m/s with wheel_radius=0.04 m gives
    +-5.0 rad/s on both wheels for a pure translation.

    Reads `sim.setpoint` (the simulator's current committed state) after a
    settle window, rather than the first entry of the received-commands
    history: on a shared session bench, a stray leftover publisher from an
    earlier test case can occasionally still be in flight for a few hundred
    milliseconds, and grabbing the *first* value seen risks catching that
    remnant instead of this test's own steady-state command.
    """
    with sil_bench.cmd_vel_publisher(linear=0.2, angular=0.0):
        time.sleep(2.0)  # allow DDS discovery of the fresh publisher
        left, right = sim.setpoint
    assert left == pytest.approx(5.0, abs=0.3)
    assert right == pytest.approx(5.0, abs=0.3)


@pytest.mark.req("REQ-ICD-003")
def test_n2b_rotation_produces_opposite_wheel_signs(sil_bench, sim):
    """N2b: a pure rotation drives the two wheels with opposite signs."""
    with sil_bench.cmd_vel_publisher(linear=0.0, angular=1.0):
        time.sleep(2.0)  # allow DDS discovery of the fresh publisher
        left, right = sim.setpoint
    assert left < 0 < right or right < 0 < left


@pytest.mark.req("REQ-ICD-001")
def test_n3_encoder_ticks_reach_joint_states(sil_bench, sim):
    """N3: simulated encoder ticks become real motion in /joint_states.

    This is the only check in the whole suite that exercises the
    `encoder_ppr` conversion end to end rather than comparing two declared
    values: it is verified against real motion of the simulated wheel.

    Position, not velocity, is the robust signal here. ENC frames land at
    20 Hz while the component reads at 50 Hz, so any single read cycle has a
    real chance of landing between two encoder updates and observing exactly
    zero instantaneous velocity: that is not a bug, it is the two rates being
    out of phase. Position is monotonic with respect to sustained motion and
    is not sensitive to which read cycle a single sample happens to land on.
    """
    with sil_bench.cmd_vel_publisher(linear=0.2, angular=0.0):
        time.sleep(0.5)
        before = sil_bench.echo_topic("/joint_states", timeout=10.0)
        time.sleep(1.5)
        after = sil_bench.echo_topic("/joint_states", timeout=10.0)
    assert before is not None and after is not None, "no /joint_states message received"
    delta = [abs(a - b) for a, b in zip(after["position"], before["position"])]
    assert any(d > 0.5 for d in delta), (
        f"wheel position should advance while commanded, delta={delta}"
    )


@pytest.mark.req("REQ-ICD-001")
def test_n4_imu_reaches_the_imu_topic(sil_bench):
    """N4: simulated IMU frames reach /imu with plausible values.

    Gravity on Z should read close to 9.81 m/s^2, which the simulator emits
    verbatim per ICD-SERIAL-001 section 6.2.
    """
    msg = sil_bench.echo_topic("/imu", timeout=8.0)
    assert msg is not None, "no /imu message received"
    az = msg["linear_acceleration"]["z"]
    assert az == pytest.approx(9.81, abs=0.5)


@pytest.mark.req("REQ-ICD-001")
def test_n5_battery_reaches_the_battery_topic(sil_bench):
    """N5: BATT frames, emitted at 1 Hz, eventually reach /battery_state."""
    msg = sil_bench.echo_topic("/battery_state", timeout=8.0)
    assert msg is not None, "no /battery_state message received"
    assert msg["voltage"] == pytest.approx(11.85, abs=0.5)


@pytest.mark.req("REQ-KIN-001")
def test_n6_saturation_observed_dynamically(sil_bench, sim):
    """N6: a command beyond the hardware envelope is saturated on the wire.

    Same requirement as TC-KIN-001, verified statically on configuration.
    Here it is verified dynamically: an oversized /cmd_vel actually produces a
    saturated WHEEL_VEL frame on the real link. This is what ANO-001 looked
    like in motion rather than on paper.
    """
    with sil_bench.cmd_vel_publisher(linear=5.0, angular=0.0):
        time.sleep(2.0)  # allow DDS discovery of the fresh publisher
        left, right = sim.setpoint
    # Saturation happens on Item B; the simulator reproduces it, so what we
    # observe here is bounded by WHEEL_CMD_MAX_RADS regardless of the
    # (unreachable) commanded value.
    assert abs(left) <= 10.0 + 1e-6
    assert abs(right) <= 10.0 + 1e-6
    assert math.isclose(abs(left), 10.0, abs_tol=0.5) or math.isclose(
        abs(right), 10.0, abs_tol=0.5
    ), f"expected the command to actually saturate, got ({left}, {right})"
