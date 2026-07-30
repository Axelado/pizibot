#!/usr/bin/env python3
"""ESP32 equipment simulator for the SIL bench.

Implements ICD-SERIAL-001 issue 1.0 over a pseudo-terminal, so that the
`pizibot_hw_interface` component can be exercised with no hardware attached:
the component opens a real serial device, in raw mode, at the real rates.

This is Software-in-the-Loop, not Hardware-in-the-Loop: the target processor is
not in the loop, and there is no real-time guarantee. What it does provide is a
peer that speaks the specified protocol, and a fault injection surface for
scenarios that cannot be provoked on the real robot.

Usage as a library::

    with Esp32Simulator() as sim:
        # point the URDF `serial_port` parameter at sim.port
        ...
        sim.faults.freeze_encoders = True

Usage standalone, for manual poking::

    python3 esp32_sim.py --verbose
"""

from __future__ import annotations

import argparse
import math
import os
import pty
import re
import select
import threading
import time
import tty
from dataclasses import dataclass, field

# --- ICD-SERIAL-001 constants ----------------------------------------------
ENCODER_PPR = 330.0
TICKS_PER_REV = 4.0 * ENCODER_PPR          # 1320, 4x quadrature
WHEEL_CMD_MAX_RADS = 10.0                  # section 5.1, saturation by Item B
TELEMETRY_PERIOD_S = 0.05                  # section 7, ENC + IMU at 20 Hz
BATT_EVERY_N_CYCLES = 20                   # section 7, BATT at 1 Hz
RX_LINE_MAX = 64                           # section 4, Item B line buffer
INT32_MIN, INT32_MAX = -2**31, 2**31 - 1

_WHEEL_VEL_RE = re.compile(r"^WHEEL_VEL\s+(\S+)\s+(\S+)\s*$")


@dataclass
class Faults:
    """Fault injection surface. Every field is safe to flip while running."""

    #: Stop emitting telemetry entirely (link goes silent).
    silent: bool = False
    #: Stop advancing the encoder counters, keep emitting frames.
    freeze_encoders: bool = False
    #: Emit ENC frames with unparsable fields.
    corrupt_encoder_frames: bool = False
    #: Drop one telemetry frame out of N. 0 disables.
    drop_one_frame_in: int = 0
    #: Extra delay applied before each telemetry burst, in seconds.
    added_latency_s: float = 0.0
    #: Split every telemetry burst across two writes, mid-frame.
    split_frames: bool = False
    #: Constant offset added to the emitted tick counters, to force a wrap.
    tick_offset: int = 0
    #: Stop honouring WHEEL_VEL, as if the command path were broken.
    ignore_commands: bool = False


@dataclass
class Received:
    """What the simulator has been told, for assertions."""

    lines: list[str] = field(default_factory=list)
    wheel_vel: list[tuple[float, float]] = field(default_factory=list)
    stops: int = 0


class Esp32Simulator:
    """A peer that speaks ICD-SERIAL-001 on a pseudo-terminal."""

    def __init__(self, verbose: bool = False):
        self._verbose = verbose
        self._master_fd, self._slave_fd = pty.openpty()
        # Raw mode up front: the component sets it too, but this closes the
        # window where the pty would echo what we write.
        tty.setraw(self._slave_fd)
        self.port: str = os.ttyname(self._slave_fd)

        self.faults = Faults()
        self.received = Received()

        self._lock = threading.Lock()
        self._setpoint = (0.0, 0.0)
        self._ticks = [0.0, 0.0]
        self._line = bytearray()
        self._running = False
        self._thread: threading.Thread | None = None
        self._cycle = 0

    # -- lifecycle ----------------------------------------------------------
    def start(self) -> "Esp32Simulator":
        self._running = True
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        for fd in (self._master_fd, self._slave_fd):
            try:
                os.close(fd)
            except OSError:
                pass

    def __enter__(self) -> "Esp32Simulator":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    # -- observation --------------------------------------------------------
    @property
    def setpoint(self) -> tuple[float, float]:
        """Last accepted setpoint, in rad/s, saturated as Item B would."""
        with self._lock:
            return self._setpoint

    @property
    def ticks(self) -> tuple[int, int]:
        with self._lock:
            return int(self._ticks[0]), int(self._ticks[1])

    def wait_for_command(self, timeout: float = 5.0) -> bool:
        """Block until at least one command line has been received."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if self.received.lines:
                    return True
            time.sleep(0.01)
        return False

    def wait_for_wheel_vel(self, timeout: float = 5.0) -> tuple[float, float] | None:
        """Block until a WHEEL_VEL command arrives, and return it."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if self.received.wheel_vel:
                    return self.received.wheel_vel[-1]
            time.sleep(0.01)
        return None

    def reset_received(self) -> None:
        with self._lock:
            self.received = Received()

    # -- ICD section 5: command parsing -------------------------------------
    def _parse_command(self, line: str) -> None:
        """Mirror the Item B parser, including its known deviations."""
        with self._lock:
            self.received.lines.append(line)

        if self.faults.ignore_commands:
            return

        match = _WHEEL_VEL_RE.match(line)
        if match:
            try:
                left = float(match.group(1))
                right = float(match.group(2))
            except ValueError:
                return                              # CV-CMD-010
            if not (math.isfinite(left) and math.isfinite(right)):
                return                              # CV-CMD-007, CV-CMD-008
            left = max(-WHEEL_CMD_MAX_RADS, min(WHEEL_CMD_MAX_RADS, left))
            right = max(-WHEEL_CMD_MAX_RADS, min(WHEEL_CMD_MAX_RADS, right))
            with self._lock:
                self._setpoint = (left, right)
                self.received.wheel_vel.append((left, right))
            return

        # ICD section 9.2: Item B uses strncmp over 8 characters, so this is a
        # prefix match. Reproduced deliberately, see CV-CMD-017.
        if line.startswith("CMD_STOP"):
            with self._lock:
                self._setpoint = (0.0, 0.0)
                self.received.stops += 1

    # -- ICD section 6: telemetry emission ----------------------------------
    def _encoder_frame(self) -> str:
        left, right = self.ticks
        if self.faults.corrupt_encoder_frames:
            return "ENC corrupted xyz\n"            # CV-TLM-004
        left = self._wrap_int32(left + self.faults.tick_offset)
        right = self._wrap_int32(right + self.faults.tick_offset)
        return f"ENC {left} {right}\n"

    @staticmethod
    def _wrap_int32(value: int) -> int:
        return (value - INT32_MIN) % (INT32_MAX - INT32_MIN + 1) + INT32_MIN

    def _imu_frame(self) -> str:
        """Angular rate about z consistent with the current wheel setpoints.

        Fixed biases so that a test can assert on the value the component
        estimates during its start-up calibration.
        """
        left, right = self.setpoint
        wheel_radius = 0.04
        wheel_separation = 0.26
        gz = (right - left) * wheel_radius / wheel_separation
        return (
            "IMU 0.0100 -0.0200 9.8100 "
            f"0.0010 -0.0020 {gz + 0.0030:.4f}\n"
        )

    def _batt_frame(self) -> str:
        return "BATT 11.850 0.420 78.0\n"

    # -- ICD section 4: line accumulation -----------------------------------
    def _accumulate(self, chunk: bytes) -> None:
        """Byte-wise accumulation, mirroring Item B exactly.

        Item B keeps a 64-byte buffer and, on the 64th character, resets the
        length to zero and **keeps accumulating**. An over-long line therefore
        has its first 63 characters discarded and its tail parsed as a command,
        rather than being dropped whole. See ICD section 9.7.
        """
        for byte in chunk:
            if byte in (0x0A, 0x0D):               # '\n' or '\r' both terminate
                if self._line:
                    self._parse_command(
                        bytes(self._line).decode(errors="replace"))
                    self._line.clear()
            elif len(self._line) < RX_LINE_MAX - 1:
                self._line.append(byte)
            else:
                self._line.clear()                 # overflow: reset, keep going

    # -- main loop ----------------------------------------------------------
    def _serve(self) -> None:
        next_tx = time.monotonic()
        last_tx = next_tx

        while self._running:
            ready, _, _ = select.select([self._master_fd], [], [], 0.005)
            if ready:
                try:
                    chunk = os.read(self._master_fd, 4096)
                except OSError:
                    break
                self._accumulate(chunk)

            now = time.monotonic()
            if now < next_tx:
                continue

            dt = now - last_tx
            last_tx = now
            next_tx += TELEMETRY_PERIOD_S
            self._cycle += 1

            if not self.faults.freeze_encoders:
                left, right = self.setpoint
                with self._lock:
                    self._ticks[0] += left * dt * TICKS_PER_REV / (2.0 * math.pi)
                    self._ticks[1] += right * dt * TICKS_PER_REV / (2.0 * math.pi)

            if self.faults.silent:
                continue
            if (self.faults.drop_one_frame_in
                    and self._cycle % self.faults.drop_one_frame_in == 0):
                continue
            if self.faults.added_latency_s:
                time.sleep(self.faults.added_latency_s)

            payload = self._encoder_frame() + self._imu_frame()
            if self._cycle % BATT_EVERY_N_CYCLES == 0:
                payload += self._batt_frame()

            self._write(payload)
            if self._verbose:
                print(f"[sim] TX {payload!r}")

    def _write(self, payload: str) -> None:
        data = payload.encode()
        try:
            if self.faults.split_frames and len(data) > 4:
                cut = len(data) // 2
                os.write(self._master_fd, data[:cut])
                time.sleep(0.005)
                os.write(self._master_fd, data[cut:])
            else:
                os.write(self._master_fd, data)
        except OSError:
            pass


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument("--seconds", type=float, default=0.0,
                        help="run for N seconds then exit, 0 means forever")
    args = parser.parse_args()

    sim = Esp32Simulator(verbose=args.verbose)
    print(f"ESP32 simulator ready on {sim.port}")
    print("Point the URDF 'serial_port' parameter at that path.")
    sim.start()
    try:
        deadline = time.monotonic() + args.seconds if args.seconds else None
        while deadline is None or time.monotonic() < deadline:
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        sim.stop()
        print(f"received {len(sim.received.lines)} command lines, "
              f"{sim.received.stops} stops")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
