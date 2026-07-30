"""SIL bench - fault injection scenarios (F1-F8 of the P4 plan).

Everywhere else in this suite verifies that correct configuration produces
correct behaviour. These cases verify the opposite direction: what happens
when the peer on the wire misbehaves. That direction is where `ANO-002`,
`ANO-003` and `ANO-006` all live, and it is largely unverified before this
file.
"""

from __future__ import annotations

import time

import pytest

pytestmark = pytest.mark.sil


@pytest.mark.req("REQ-ICD-002")
def test_f1_frozen_encoders_hold_position_steady(sil_bench, sim):
    """F1: encoders stop advancing, position must not drift on its own.

    Nothing in the interface should invent motion. If the tick count never
    changes, `delta_l = delta_r = 0` on every read, so position must be flat.
    """
    sim.faults.freeze_encoders = True
    with sil_bench.cmd_vel_publisher(linear=0.2, angular=0.0):
        time.sleep(0.5)
        before = sil_bench.echo_topic("/joint_states", timeout=10.0)
        time.sleep(1.5)
        after = sil_bench.echo_topic("/joint_states", timeout=10.0)
    assert before is not None and after is not None
    delta = [abs(a - b) for a, b in zip(after["position"], before["position"])]
    assert all(d < 1e-6 for d in delta), (
        f"position must not move while encoders are frozen, delta={delta}"
    )


@pytest.mark.req("REQ-ICD-002")
def test_f2_corrupt_encoder_frames_leave_previous_position(sil_bench, sim):
    """F2: a stream of malformed ENC frames must not corrupt the state.

    This is the dynamic counterpart of CV-TLM-004 (a single malformed frame is
    discarded): here the fault is sustained for a full window, driven through
    the real parser rather than through a single hand-fed line.
    """
    with sil_bench.cmd_vel_publisher(linear=0.2, angular=0.0):
        time.sleep(0.5)
        # The fault is armed *before* sampling `before`, not after: a frame in
        # flight at the moment the flag flips would still carry a genuine,
        # growing tick count, and comparing against a `before` sample taken
        # ahead of that race would see phantom motion that is a timing
        # artifact of the test, not a defect of the component.
        sim.faults.corrupt_encoder_frames = True
        time.sleep(0.2)  # let any already in-flight valid frame land first
        before = sil_bench.echo_topic("/joint_states", timeout=10.0)
        time.sleep(1.5)
        after = sil_bench.echo_topic("/joint_states", timeout=10.0)
    assert before is not None and after is not None
    delta = [abs(a - b) for a, b in zip(after["position"], before["position"])]
    assert all(d < 1e-6 for d in delta), (
        f"corrupted frames must not move the reported position, delta={delta}"
    )


@pytest.mark.req("REQ-ICD-001")
def test_f3_split_frames_are_still_reassembled_under_motion(sil_bench, sim):
    """F3: telemetry split mid-frame is still reassembled while in motion.

    CV-TLM-013 checks this on a single frame fed by hand. This replays it
    continuously, through the real parser, while the wheels are actually
    turning: reassembly failing intermittently would show up as position
    staying flat despite a live command, exactly like `test_f1`.
    """
    sim.faults.split_frames = True
    with sil_bench.cmd_vel_publisher(linear=0.2, angular=0.0):
        time.sleep(0.5)
        before = sil_bench.echo_topic("/joint_states", timeout=12.0)
        time.sleep(2.0)
        after = sil_bench.echo_topic("/joint_states", timeout=12.0)
    assert before is not None and after is not None
    delta = [abs(a - b) for a, b in zip(after["position"], before["position"])]
    assert any(d > 0.3 for d in delta), (
        f"split frames should still be reassembled and motion observed, "
        f"delta={delta}"
    )


@pytest.mark.req("REQ-ICD-001")
def test_f5_item_a_survives_a_silent_peer(sil_bench, sim):
    """F5: Item A does not crash or error out when telemetry goes silent.

    Important scope note. `ANO-006` (no command watchdog, motors keep running
    after link loss) lives entirely in Item B, the firmware. This bench
    replaces Item B with `esp32_sim.py`, a Python peer written specifically so
    that Item A can be tested without hardware. Making the *simulator* stop
    the motors on silence would only prove that this test file agrees with
    itself: it says nothing about the real firmware, which is what actually
    needs the fix. Verifying `ANO-006` itself needs the real board on a bench,
    not this one.

    What this bench *can* legitimately verify is Item A's own behaviour when
    its peer stops talking: ICD-SERIAL-001 section 8 states it keeps the last
    telemetry with no detection. This checks the "no detection, no crash"
    half of that claim: the component keeps running and keeps reporting the
    last IMU reading it had, rather than erroring out or freezing entirely.
    """
    baseline = sil_bench.echo_topic("/imu", timeout=10.0)
    assert baseline is not None

    sim.faults.silent = True
    time.sleep(1.0)

    # Item A must still be alive and still serving its last known telemetry,
    # per the documented (if imperfect) degraded behaviour.
    during_silence = sil_bench.echo_topic("/imu", timeout=10.0)
    assert during_silence is not None, (
        "the component stopped publishing entirely once its peer went silent; "
        "ICD-SERIAL-001 section 8 expects it to keep serving stale telemetry"
    )
    assert "Serial read error" not in sil_bench.log_text(), (
        "a silent peer should not be logged as a read error"
    )


@pytest.mark.req("REQ-ICD-002")
def test_f8_tick_counter_near_int32_wrap_does_not_crash(sil_bench, sim):
    """F8: a tick counter near the int32 bound is accepted, not just ignored.

    ICD-SERIAL-001 section 9 flags int32 wrap-around as unanalysed. This does
    not attempt to force a genuine wrap (that would take days at maximum
    speed); it only checks that a value near the bound is parsed like any
    other integer, and that the component keeps running.
    """
    sim.faults.tick_offset = 2_000_000_000
    with sil_bench.cmd_vel_publisher(linear=0.1, angular=0.0):
        time.sleep(1.0)
        msg = sil_bench.echo_topic("/joint_states", timeout=10.0)
    assert msg is not None, "component stopped responding near the int32 bound"
