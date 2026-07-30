# ICD-SERIAL-001 - Pi to ESP32 motor control serial link

| | |
|---|---|
| **Identifier** | ICD-SERIAL-001 |
| **Issue** | 1.0 |
| **Date** | 2026-07-30 |
| **Status** | As-built. Reconstructed from the two implementations, not written ahead of them |
| **Item A** | `pizibot_hw_interface` - ros2_control system component, Raspberry Pi 5 |
| **Item B** | `pizibot_esp32_fw` - motor control firmware, ESP32 |
| **Author** | Mathias-Axel NIATO |

> **Honest framing.** In a proper V-model this document precedes both
> implementations and constrains them. Here it was written afterwards, by
> reading the two sides and capturing the traffic. It therefore describes what
> the link *does*, not what it *should* do. Section 9 lists the points where
> those two differ.

---

## 1. Purpose

This document is the single authoritative definition of the serial interface
between the ROS 2 hardware interface running on the Raspberry Pi and the motor
control firmware running on the ESP32.

Neither implementation is the specification. Both are verified against this
document, independently. Testing one against the other would let two
compensating errors pass unnoticed.

## 2. Applicable items

| Item | Repository | File carrying the interface |
|---|---|---|
| A | `Axelado/pizibot_hw_interface` | `src/pizibot_hw_interface.cpp` |
| B | `Axelado/pizibot_esp32_fw` | `components/serial_comm/serial_comm.c` |
| Config | `Axelado/pizibot` | `pizibot_description/urdf/control.xacro` |

## 3. Physical layer

| Property | Value | Enforced by |
|---|---|---|
| Link | UART, point to point | ESP32 `UART_NUM_0` |
| Baud rate | 115200 | Both sides. Item A default, overridable by the `baud_rate` URDF parameter |
| Frame | 8 data bits, no parity, 1 stop bit | Both |
| Flow control | None | Both |
| Item A device | `/dev/ttyESP32`, a udev alias | Mandatory URDF parameter, see `ANO-005` |
| Item A read mode | `VMIN=0`, `VTIME=1`, that is a 100 ms read timeout | `open_serial()` |
| Item B RX driver buffer | 256 bytes | `RX_BUF_SZ` |

Item A places the port in raw mode (`c_lflag = 0`): no echo, no canonical
processing.

## 4. Framing

Line-oriented ASCII. One message per line.

| Property | Item A to B | Item B to A |
|---|---|---|
| Terminator emitted | `\n` | `\n` |
| Terminator accepted | n/a | `\n` and `\r` both terminate |
| `\r` handling | n/a | Item A discards `\r` |
| Maximum line length | unbounded (`std::string`) | **63 characters**. See the overflow rule below |
| Empty lines | ignored | ignored |
| Encoding | US-ASCII, `.` as decimal separator | idem |

**Overflow rule on Item B.** On the 64th character of a line, Item B resets its
buffer length to zero and **keeps accumulating**. An over-long line therefore
has its first 63 characters discarded and its **tail parsed as a command**. The
line is not dropped whole, contrary to what the source comment claims. See
section 9.7.

There are **no sequence numbers, no checksums and no acknowledgements**. A lost
or corrupted frame is simply lost.

## 5. Messages, Item A to Item B (commands)

### 5.1 `WHEEL_VEL`

```
WHEEL_VEL <left> <right>\n
```

| Field | Unit | Type | Range | Notes |
|---|---|---|---|---|
| `left` | rad/s | float, emitted as `%.4f` | see below | Left wheel angular velocity |
| `right` | rad/s | float, emitted as `%.4f` | see below | Right wheel angular velocity |

- Sign convention: **positive means forward**. Left field always precedes right.
- Parsed by Item B with `sscanf("WHEEL_VEL %f %f")`. Exactly two conversions are
  required; anything else leaves the setpoints unchanged.
- Non-finite values (`nan`, `inf`) are **rejected** by Item B and leave the
  setpoints unchanged.
- **Saturation is applied by Item B**, not by Item A, to
  `±WHEEL_CMD_MAX_RADS = ±10.0 rad/s`. A command beyond that range is accepted
  and silently clamped. See `ANO-001`.
- Emission rate: once per `controller_manager` update cycle, 50 Hz in the
  deployed configuration.

### 5.2 `CMD_STOP`

```
CMD_STOP\n
```

Sets both setpoints to zero.

- Matched by Item B with `strncmp(line, "CMD_STOP", 8)`, which is a **prefix
  match**: any line starting with `CMD_STOP` triggers it. See section 9.
- Emitted by Item A on activation, on deactivation, and on every write cycle
  where both commanded velocities are below `1e-6` in absolute value.

### 5.3 Unknown commands

Silently ignored by Item B. No error is reported back.

## 6. Messages, Item B to Item A (telemetry)

### 6.1 `ENC`

```
ENC <left> <right>\n
```

| Field | Unit | Type | Notes |
|---|---|---|---|
| `left` | ticks | `int32`, emitted as `%ld` | Cumulative, signed |
| `right` | ticks | `int32`, emitted as `%ld` | Cumulative, signed |

- **1320 ticks per wheel revolution** (`4 × ENCODER_PPR`, `ENCODER_PPR = 330`,
  4× quadrature). This constant is duplicated in Item A as the `encoder_ppr`
  URDF parameter and must agree.
- Counters accumulate since firmware boot. They are not reset by `CMD_STOP`.
- Rate: **20 Hz**.
- Conversion applied by Item A:
  `rad/s = (Δticks / 1320) × 2π / Δt`

### 6.2 `IMU`

```
IMU <ax> <ay> <az> <gx> <gy> <gz>\n
```

| Field | Unit | Type |
|---|---|---|
| `ax`, `ay`, `az` | m/s² | float, emitted as `%.4f` |
| `gx`, `gy`, `gz` | rad/s | float, emitted as `%.4f` |

- **Raw values.** No bias removal, no gravity removal, no orientation
  quaternion. Item A subtracts a gyro bias it estimates itself at activation.
- Expressed in the `imu_link` frame, which is yaw-rotated by -90° relative to
  `base_link`.
- Rate: **20 Hz**.

### 6.3 `BATT`

```
BATT <voltage> <current> <percent>\n
```

| Field | Unit | Type |
|---|---|---|
| `voltage` | V | float, emitted as `%.3f` |
| `current` | A | float, emitted as `%.3f` |
| `percent` | % | float, emitted as `%.1f` |

- Rate: **1 Hz**, that is every 20th transmission cycle.

### 6.4 Item A parsing rules

Item A dispatches on a prefix (`ENC`, `IMU`, `BATT`) then applies `sscanf` and
requires the exact conversion count (2, 6 and 3 respectively). A frame that
fails the count is discarded silently, leaving the previous value in place.

Lines shorter than 3 characters are discarded before dispatch.

## 7. Timing budget

| Activity | Period | Rate |
|---|---|---|
| Item B telemetry task (`ENC`, `IMU`) | 50 ms | 20 Hz |
| Item B telemetry task (`BATT`) | 1000 ms | 1 Hz |
| Item B command polling task | 20 ms | 50 Hz |
| Item B control loop (PID) | 10 ms | 100 Hz |
| Item A command emission | 20 ms | 50 Hz, tied to `controller_manager` |
| Item A reception | continuous, dedicated thread, 100 ms read timeout | |

Item A emits commands at 50 Hz while Item B polls at 50 Hz: no accumulation is
expected, the ESP32 driver buffer absorbing jitter. At approximately 40 bytes
per frame and 40 frames per second in each direction, the link runs at about
2 % of its 115200 baud capacity.

## 8. Degraded behaviour

| Event | Specified behaviour | Implemented |
|---|---|---|
| Malformed frame | Discard, keep previous value | Yes, both sides |
| Non-finite `WHEEL_VEL` | Reject | Yes, Item B |
| Line longer than 63 characters | Discard, reset buffer | Yes, Item B |
| Frame split across reads | Reassemble | Yes, both sides accumulate to the terminator |
| **Loss of link, Item A silent** | **Item B shall stop the motors** | **NO. See `ANO-006`** |
| Loss of link, Item B silent | Item A keeps the last telemetry | Yes, no detection |
| Device disappears | Item A logs a read error and stops its RX thread | Yes |

## 9. Known non-conformances and open points

1. **No command watchdog on Item B** (`ANO-006`, major). Item B holds the last
   received setpoint indefinitely. If the link is lost while the ESP32 remains
   powered, the motors keep running. This is the most serious gap in this
   interface.

2. **`CMD_STOP` prefix matching.** `strncmp(..., 8)` accepts any line starting
   with `CMD_STOP`, for example `CMD_STOPPED`. Harmless today because no such
   command exists, but the tolerance is unintended and should be tightened to an
   exact match.

3. **Saturation placed on the receiving side.** Item A can emit a command it
   knows to be unreachable, and only Item B clamps it. Item A has no feedback
   that its command was clamped. Root cause of `ANO-001`.

4. **`ENCODER_PPR` duplicated.** Declared in Item B (`config.h`) and in Item A
   (URDF parameter). Nothing verifies the two agree. A mismatch scales all
   odometry silently.

5. **No link health indication.** Neither side can distinguish "the peer is
   silent" from "the peer has nothing to say".

6. **Over-long lines have their tail executed** (section 4). A line of any
   length whose last 63 characters before the terminator form a valid command
   is executed. The intent of the code was to drop the whole line. Low
   likelihood on a point-to-point link with a single well-behaved peer, but the
   tolerance is unintended and it is an input-validation weakness.

7. **`int32` counter wrap-around unspecified.** At maximum speed the counters
   wrap after roughly 11 days of continuous running. Item A computes a
   difference between successive readings, so a single wrap produces one
   corrupted velocity sample. Not analysed further.

   *(numbering: this was item 6 before the tail-execution finding was added)*

## 10. Verification

This interface is verified by conformance test vectors derived from this
document, in `ivv/interfaces/icd_serial_001_vectors.yaml`, applied
**independently** to each item:

- Item A: exercised through the SIL bench, which implements this ICD
  (`pizibot_hw_interface/test/`).
- Item B: to be exercised by host-side unit tests on the extracted parser,
  see chantier P3.

## 11. Change control

Any change to this document invalidates the conformance of both items until
they are re-verified. The issue number in the header is the reference: a test
report cites the ICD issue it was run against.
