# GCSP v1 on the NEMA 23 board

GCSP v1 (Grafito CAN Stepper Protocol) is the wire protocol between a host and the board's
firmware. It is the same protocol as the NEMA 17 boards; the parameter table is NEMA 23 specific.
You only need this page to write your own host or to debug the raw link: the Python library
encodes and decodes everything here. The source of truth is
[`canstepper23/protocol.py`](../canstepper23/protocol.py) and
[`canstepper23/telemetry.py`](../canstepper23/telemetry.py).

## Frames and IDs

Classic CAN, **1 Mbit/s**, 11-bit standard IDs, up to 8 data bytes.

```
CAN ID = (node_id << 6) | msg_id
```

| Field | Range | Meaning |
|---|---|---|
| `node_id` | 1–31 | One board. **0 = broadcast** to every board |
| `msg_id` | 0–31 | Command, host → node |
| `msg_id` | 32–63 | Telemetry, node → host |

All multi-byte values are **little-endian**. A remote (RTR) frame with a telemetry `msg_id` asks
the node to send that telemetry now.

## USB-C serial bridge

Over USB-C the board is a USB serial port (USB ID `0483:5740`, 115200 baud; the baud rate is
ignored by USB). Each frame is one text line:

```
<CAN ID, hex> <RTR 0|1> <payload, hex>\n
```

The payload length is implied by the number of hex digits (0–16). Lines starting with `#` are
debug output; ignore them. Examples for node 1:

| Line | Meaning |
|---|---|
| `0 0 ` | PING, broadcast: every node answers with STATUS |
| `43 0 01` | ENABLE 1 |
| `44 0 0000000000805640` | MOVE_ABS to 90.0° (f64) |
| `46 0 0000B443` | MOVE_VEL at 360.0 deg/s (f32) |
| `49 0 041E000000` | SET_PARAM 4 (RUN_CURRENT) = 30 |
| `61 1 ` | RTR: send POSITION now |
| `67 0 04001E000000` | Reply: PARAM 4, status OK, value 30 |
| `60 0 4100000101010103` | Reply: STATUS: enabled, encoder OK, IDLE, no fault, fw 1.1, protocol 1, node 1, both limit inputs high (idle) |

The board on USB-C answers for itself and bridges frames to and from the other nodes on its CAN
bus.

## Commands (host → node)

| ID | Name | Payload | Notes |
|---:|---|---|---|
| 0 | PING | — | Node answers with STATUS |
| 1 | ESTOP | — | Instant stop, driver off; latched until ENABLE 1 |
| 2 | STOP | — | Ramped stop; driver stays on |
| 3 | ENABLE | u8 0/1 | 1 also clears an e-stop latch. Boards boot disabled |
| 4 | MOVE_ABS | f64 degrees | Absolute move; EVENT MOVE_DONE at the end |
| 5 | MOVE_REL | f64 degrees | Relative to the active target if any |
| 6 | MOVE_VEL | f32 deg/s, signed | Continuous rotation (`run()`) |
| 7 | SET_ZERO | — | Stop and call this position 0° |
| 8 | HOME | u8 method, i8 direction, f32 deg/s | 0 set zero, 1 limit switch. Seek open loop, zero at the trigger, back off HOMING_BACKOFF. Unknown method: HOMING_FAILED detail 255 |
| 9 | SET_PARAM | u8 id, 4-byte value | Node answers with PARAM |
| 10 | GET_PARAM | u8 id | Node answers with PARAM |
| 11 | SAVE_CONFIG | — | Store the parameter table in flash. No reply. Refused while moving |
| 12 | LOAD_DEFAULTS | — | Factory values (the node keeps its ID) |
| 15 | SET_POSITION | f64 degrees | Relabel the current position; the shaft doesn't move |
| 16 | LUT | u8 action: 0 calibrate, 1 enable, 2 disable, 3 clear | Encoder LUT. Calibrate turns the shaft one revolution each way (~45 s), stores the table in flash, sets LUT_ENABLE 1 and answers EVENT LUT_DONE or LUT_FAILED |
| 13, 14, 17–20 | FOLLOW, FOLLOW_SYNC, OTA_* | | Reserved: not on NEMA 23 |

Moves on a disabled or e-stopped node are ignored by the firmware; the library refuses them on the
host first (`NotSupported`, `EStopActive`).

## Telemetry (node → host)

| ID | Name | Payload |
|---:|---|---|
| 32 | STATUS | 8 bytes: u8 flags, u8 mode, u8 fault, u8 fw major, u8 fw minor, u8 protocol version, u8 node ID, u8 limit diagnostics |
| 33 | POSITION | f64 encoder angle, degrees |
| 34 | MOTION | f32 velocity deg/s, f32 position error degrees |
| 35 | TARGET | f64 active target, degrees |
| 36 | EVENT | u8 event, u8 detail, f32 data |
| 37 | DRIVER | 8 bytes of TMC5160 diagnostics (below) |
| 38 | ENV | f32 MCU temperature °C, f32 supply voltage V |
| 39 | PARAM | u8 id, u8 status (0 OK, 1 UNKNOWN, 2 REJECTED), 4-byte value |
| 41 | CAN_HEALTH | u8 state (0 stopped, 1 running, 2 bus-off, 3 recovering), u8 TX errors, u8 RX errors, u8 recoveries, u16 TX failed, u16 bus errors |
| 42 | ENC_COUNTS | i64 multi-turn encoder counts, 16384 per revolution |
| 43 | PID_STATUS | u8 state (0 idle, 1 running, 2 settled/holding, 3 fault), u8 fault, f32 output deg/s. Sent at `FAST_RATE_HZ` while closed loop is active |
| 44 | LUT_STATUS | u8 valid, u8 enabled, u16 points (200), f32 peak correction, degrees |
| 40, 45 | FOLLOW_STATUS, OTA_STATUS | Reserved: not sent on NEMA 23 |

**Periodic telemetry:** POSITION and MOTION at `FAST_RATE_HZ` (default 10 Hz); STATUS, DRIVER and
ENV at `SLOW_RATE_HZ` (default 1 Hz). 0 turns a group off. Everything else is sent on request (RTR)
or as a reply.

### STATUS

Byte 0, flags:

| Bit | Mask | Flag |
|---:|---|---|
| 0 | `0x01` | enabled |
| 1 | `0x02` | moving |
| 2 | `0x04` | homed |
| 3 | `0x08` | e-stopped |
| 4 | `0x10` | limit input active |
| 5 | `0x20` | stall latched |
| 6 | `0x40` | encoder OK (sees the magnet) |

Byte 1, mode: 0 IDLE, 1 POSITION, 2 VELOCITY, 3 HOMING. The node returns to IDLE after
MOVE_DONE.

Byte 2, fault: 0 none, 1 encoder, 2 no progress, 3 homing timeout, 4 driver over-temperature,
5 driver short, 6 driver undervoltage/reset, 7 driver SPI lost, 8 supply outside 18–52 V,
10 endstop homing refused (limit already active). Code 9 (move refused: SDMODE switch in
STEP/DIR) is only sent in a FAULT event, never latched here.

Byte 7, diagnostics: bit 0 PB4 input reads high, bit 1 PB5 input reads high, bit 2 limit
input enabled, bit 3 limit polarity active-high, bit 4 SDMODE switch in STEP/DIR (Mode A).

### EVENT

| Event | Meaning |
|---:|---|
| 1 | BOOT |
| 2 / 3 | Limit input hit / released |
| 4 | STALL |
| 5 / 6 | HOMING_DONE / HOMING_FAILED (detail = method; 255 = method not supported). FAILED also on timeout (fault HOMING_TIMEOUT), limit already active (fault HOMING_SWITCH_ACTIVE = 10), or a stop / new move / driver off during homing |
| 7 | MOVE_DONE |
| 8 | ESTOP |
| 9 | FAULT (detail = fault code) |
| 10 | LUT_DONE (data = peak correction, degrees) |
| 11 | LUT_FAILED (detail: 1 driver off, e-stopped, moving or STEP/DIR; 2 encoder not OK or flash write failed; 3 steps implausible; 4 already running) |

### DRIVER

| Bytes | Content |
|---|---|
| 0–1 | u16 StallGuard result (SG_RESULT) |
| 2 | bit 0 SPI OK, 1 over-temperature pre-warning, 2 over-temperature shutdown, 3 short to GND A, 4 short to GND B, 5 low-side short A, 6 low-side short B, 7 open load A |
| 3 | bit 0 open load B, bits 1–4 always 0 on the TMC5160, 5 StealthChop, 6 standstill, 7 StallGuard |
| 4 | GSTAT: bit 0 reset, 1 driver error, 2 charge-pump undervoltage |
| 5 | Actual current scale CS_ACTUAL (0–31) |
| 6–7 | u16 TSTEP (time between steps, saturated) |

Open load is only reliable while the motor turns slowly.

## Parameters

Value format: `I` = u32, `i` = i32, `f` = f32. Ranges are the library's limits. The firmware is
stricter on three: `RUN_CURRENT` up to 65 %, `MICROSTEPS` 256 only and `STEALTHCHOP` 0 only; it
answers other values with an error and keeps the old value (`ParamRejected` in the library).

| ID | Name | Format | Default | Range | Meaning |
|---:|---|---|---|---|---|
| 1 | NODE_ID | I | 1 | 1–31 | CAN node address |
| 2 | STEPS_PER_REV | I | 200 | 1–100000 | Full steps per motor revolution |
| 3 | MICROSTEPS | I | 256 | 1–256, power of two | TMC5160 microsteps |
| 4 | RUN_CURRENT | I | 50 | 1–100 | Run current, % of 3.06 A rms |
| 5 | HOLD_CURRENT | I | 20 | 0–100 | Standstill current, % |
| 7 | INVERT_DIR | I | 0 | 0–1 | Reverse the motor direction |
| 8 | CLOSED_LOOP | I | 0 | 0–1 | Position moves on the encoder (needs the LUT) |
| 9 | MAX_SPEED | f | 18000 (3000 rpm) | 0.5–42000 | Position-move speed, deg/s |
| 10 | ACCELERATION | f | 1440 | 0.5–30000 | deg/s² |
| 11 | CL_MAX_SPEED | f | 18000 (3000 rpm) | 0.001–42000 | Closed-loop S-curve cruise, deg/s (the lower of this and MAX_SPEED) |
| 12 | CL_MAX_ACCEL | f | 1440 | 0.001–30000 | Closed-loop S-curve acceleration, deg/s² |
| 13 | PID_KP | f | 10 | 0–10⁶ | Closed loop: v = v_ff + Ka·a_ff + Kp·e + Ki·∫e + Kd·(v_ff − v_measured) |
| 14 | PID_KI | f | 0.3 | 0–10⁶ | |
| 15 | PID_KD | f | 0.35 | 0–10⁶ | |
| 16 | PID_TOLERANCE | f | 0.35 | 0.001–360 | Settled when within this, degrees |
| 17 | FAST_RATE_HZ | I | 10 | 0–500 | POSITION and MOTION rate (0 = off) |
| 18 | SLOW_RATE_HZ | I | 1 | 0–500 | STATUS, DRIVER and ENV rate (0 = off) |
| 19 | ENABLE_ON_BOOT | I | 0 | 0–1 | Enable the driver at power-on |
| 20 | ZERO_ON_BOOT | I | 0 | 0–1 | Zero the position at power-on |
| 22 | ENDSTOP_ENABLE | I | 0 | 0–1 | Limit input enabled |
| 23 | ENDSTOP_ACTIVE_HIGH | I | 0 | 0–1 | Limit polarity (0 = active low) |
| 24 | ENDSTOP_ACTION | I | 1 | 0–2 | 0 report, 1 stop, 2 stop and zero |
| 25 | HOMING_CURRENT | I | 0 | 0–100 | Current while homing (0 = keep) |
| 26 | HOMING_BACKOFF | f | 2.0 | 0–36000 | Back-off after the trigger, degrees |
| 27 | HOMING_TIMEOUT_MS | I | 30000 | 100–600000 | Homing timeout, ms |
| 28 | STEALTHCHOP | I | 0 | 0–1 | Chopper mode: 0 = SpreadCycle |
| 29 | LUT_ENABLE | I | 0 | 0–1 | Apply the encoder LUT (needs a calibrated table) |
| 30 | CL_MAX_JERK | f | 0 | 0–10⁹ | Closed-loop jerk, deg/s³ (0 = CL_MAX_ACCEL / 0.05 s) |
| 31 | PID_KA | f | 0 | 0–1 | Acceleration feedforward, seconds (NEMA 17: 0.04, which overshoots on NEMA 23 at high acceleration) |
| 64 | BOARD_TYPE | I | 23 | — | Read-only: 23 on a NEMA 23 board |
| 65 | SGT | i | 0 | −64–63 | TMC5160 StallGuard2 threshold |
| 66 | TCOOLTHRS | f | 0 | 0–42000 | Minimum speed for StallGuard2, deg/s |

IDs 6 and 21 belong to the NEMA 17 boards and are never reused: a NEMA 23 board
answers UNKNOWN (with a zero value). A REJECTED value leaves the parameter unchanged; the PARAM
reply echoes the value you sent, so read it back with GET_PARAM if you need the current one.
