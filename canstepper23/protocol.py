# Adapted from can_stepper/canstepper/protocol.py (grafito-canstepper 0.2.1, commit 30dcde9).
"""Grafito CAN Stepper Protocol v1 (GCSP v1) — frame codecs and registries.

This module is the single source of truth for the wire protocol shared with
the NEMA 23 board firmware (STM32H503 + TMC5160 + MT6701):

* CAN ID layout: 11-bit standard ID = ``(node_id << 6) | msg_id``.
  ``node_id`` 1–31 addresses one board, 0 broadcasts to every board.
  ``msg_id`` 0–31 are commands (host → node), 32–63 telemetry (node → host).
  A remote (RTR) frame carrying a telemetry msg_id asks the node to transmit
  that telemetry immediately.
* All multi-byte values are little-endian.
* Serial bridge line format (USB CDC, 115200 baud):
  ``"<CAN_ID hex> <RTR 0|1> <payload hex>\\n"`` — payload length is implied
  by the hex digit count. Lines starting with ``#`` are debug output.

The wire format is GCSP v1, identical to the NEMA 17 boards. Command and
telemetry IDs that the NEMA 23 firmware does not implement stay listed so the
IDs remain reserved; the parameter table (``PARAMS``) is NEMA 23 specific.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import Dict, Optional, Union

PROTOCOL_VERSION = 1
BROADCAST = 0
MAX_NODE_ID = 31

#: EVENT HOMING_FAILED ``detail`` sent when the firmware does not implement
#: the requested homing method (method > 2). Otherwise ``detail`` is the method.
HOMING_DETAIL_UNSUPPORTED = 255

#: BOARD_TYPE parameter value reported by a NEMA 23 board.
BOARD_TYPE_NEMA23 = 23


class Cmd(IntEnum):
    """Command message IDs (host -> node, msg_id 0-31)."""

    PING = 0            # no payload; node answers with STATUS
    ESTOP = 1           # no payload; instant stop + driver disable (latched)
    STOP = 2            # no payload; ramped stop, driver stays enabled
    ENABLE = 3          # u8 (0/1); enabling clears an e-stop latch
    MOVE_ABS = 4        # f64 target degrees
    MOVE_REL = 5        # f64 delta degrees
    MOVE_VEL = 6        # f32 signed deg/s
    SET_ZERO = 7        # no payload; stop and define zero here
    HOME = 8            # u8 method, i8 direction, f32 speed deg/s
    SET_PARAM = 9       # u8 param_id, 4-byte value; node answers with PARAM
    GET_PARAM = 10      # u8 param_id; node answers with PARAM
    SAVE_CONFIG = 11    # persist the parameter table to flash
    LOAD_DEFAULTS = 12  # factory defaults (node keeps its ID)
    FOLLOW = 13         # reserved: not implemented on NEMA 23
    FOLLOW_SYNC = 14    # reserved: not implemented on NEMA 23
    SET_POSITION = 15   # f64 logical angle here; shaft does not move
    LUT = 16            # u8 LutAction (firmware 1.0 P7)
    OTA_BEGIN = 17      # reserved: not implemented on NEMA 23
    OTA_DATA = 18       # reserved: not implemented on NEMA 23
    OTA_FINISH = 19     # reserved: not implemented on NEMA 23
    OTA_ABORT = 20      # reserved: not implemented on NEMA 23


class Tel(IntEnum):
    """Telemetry message IDs (node -> host, msg_id 32-63)."""

    STATUS = 32         # u8 flags, u8 mode, u8 fault, u8 fw_major, u8 fw_minor,
                        # u8 proto_version, u8 node_id, u8 diag (always 8 bytes)
    POSITION = 33       # f64 encoder angle in degrees
    MOTION = 34         # f32 measured velocity deg/s, f32 position error deg
    TARGET = 35         # f64 active target degrees
    EVENT = 36          # u8 event, u8 detail, f32 data
    DRIVER = 37         # TMC5160 diagnostics (8 bytes):
                        #   u16 stallguard (SG_RESULT),
                        #   u8 flags_a (spi_ok|otpw|ot|s2ga|s2gb|s2vsa|s2vsb|ola),
                        #   u8 flags_b (olb|0|0|0|0|stealth|standstill|stallguard),
                        #   u8 gstat (reset|drv_err|uv_cp),
                        #   u8 cs_actual (0..31),
                        #   u16 interstep (TSTEP, saturated)
    ENV = 38            # f32 mcu temperature C, f32 bus voltage V
    PARAM = 39          # u8 param_id, u8 status, 4-byte value
    FOLLOW_STATUS = 40  # reserved: not implemented on NEMA 23
    CAN_HEALTH = 41     # u8 state, u8 tx_err, u8 rx_err, u8 recoveries,
                        # u16 tx_failed, u16 bus_errors
    ENC_COUNTS = 42     # i64 multi-turn encoder counts (16384 per rev)
    PID_STATUS = 43     # u8 state, u8 fault, f32 output deg/s (closed loop, P8)
    LUT_STATUS = 44     # u8 valid, u8 enabled, u16 points, f32 peak correction deg (P7)
    OTA_STATUS = 45     # reserved: not implemented on NEMA 23


class Event(IntEnum):
    BOOT = 1
    ENDSTOP_HIT = 2
    ENDSTOP_RELEASED = 3
    STALL = 4
    HOMING_DONE = 5
    HOMING_FAILED = 6   # detail = HOMING_DETAIL_UNSUPPORTED if the method is not implemented
    MOVE_DONE = 7
    ESTOP = 8
    FAULT = 9
    LUT_DONE = 10       # data = peak correction, deg
    LUT_FAILED = 11     # detail = reason (see StepperNode.calibrate_encoder_lut)


#: Events a blocking move waits for. ENDSTOP_HIT ``detail`` is what the board did:
#: 0 reported only (ENDSTOP_ACTION 0), 1 stopped, 2 stopped and set zero; 1 and 2
#: end the move with :class:`~canstepper23.exceptions.EndstopHit`.
MOTION_EVENTS = (Event.MOVE_DONE, Event.FAULT, Event.ESTOP, Event.ENDSTOP_HIT)


class Mode(IntEnum):
    IDLE = 0
    POSITION = 1
    VELOCITY = 2
    HOMING = 3
    FOLLOW = 4          # reserved: not implemented on NEMA 23
    LUT = 5             # encoder LUT calibration running
    OTA = 6             # reserved: not implemented on NEMA 23


class LutAction(IntEnum):
    """Payload byte 0 of ``Cmd.LUT`` (as on the NEMA 17 boards)."""

    CALIBRATE = 0
    ENABLE = 1
    DISABLE = 2
    CLEAR = 3


class Fault(IntEnum):
    NONE = 0
    ENCODER = 1
    NO_PROGRESS = 2
    HOMING_TIMEOUT = 3
    DRIVER_OT = 4        # TMC over-temperature shutdown (OT)
    DRIVER_SHORT = 5     # TMC short-to-GND or low-side short
    DRIVER_UV = 6        # TMC5160 charge-pump undervoltage or unexpected reset
    DRIVER_SPI = 7       # TMC5160 stopped answering on SPI
    SUPPLY_V = 8         # supply voltage outside the firmware's window (18-52 V)
    STEP_DIR = 9         # EVENT only: move refused, SDMODE switch in STEP/DIR position
    HOMING_SWITCH_ACTIVE = 10  # endstop homing refused: limit input already active (NEMA 17: 6)


class HomeMethod(IntEnum):
    SET_ZERO = 0
    ENDSTOP = 1
    STALLGUARD = 2


class EndstopAction(IntEnum):
    REPORT = 0
    STOP = 1
    STOP_AND_ZERO = 2


class ParamStatus(IntEnum):
    OK = 0
    UNKNOWN = 1
    REJECTED = 2


# STATUS flag bits (byte 0 of Tel.STATUS)
FLAG_ENABLED = 0x01
FLAG_MOVING = 0x02
FLAG_HOMED = 0x04
FLAG_ESTOPPED = 0x08
FLAG_ENDSTOP = 0x10
FLAG_STALLED = 0x20
FLAG_ENCODER_OK = 0x40


class Param(IntEnum):
    """NEMA 23 parameter IDs for SET_PARAM/GET_PARAM (see ``PARAMS``).

    IDs shared with GCSP v1 keep their number and meaning. IDs in
    ``RESERVED_PARAM_IDS`` exist on the NEMA 17 boards only and are never
    reused here (the NEMA 23 firmware answers UNKNOWN). New NEMA 23
    parameters start at 64.
    """

    NODE_ID = 1
    STEPS_PER_REV = 2
    MICROSTEPS = 3
    RUN_CURRENT = 4
    HOLD_CURRENT = 5
    INVERT_DIR = 7
    CLOSED_LOOP = 8
    MAX_SPEED = 9
    ACCELERATION = 10
    CL_MAX_SPEED = 11
    CL_MAX_ACCEL = 12
    PID_KP = 13
    PID_KI = 14
    PID_KD = 15
    PID_TOLERANCE = 16
    FAST_RATE_HZ = 17
    SLOW_RATE_HZ = 18
    ENABLE_ON_BOOT = 19
    ZERO_ON_BOOT = 20
    ENDSTOP_ENABLE = 22
    ENDSTOP_ACTIVE_HIGH = 23
    ENDSTOP_ACTION = 24
    HOMING_CURRENT = 25
    HOMING_BACKOFF = 26
    HOMING_TIMEOUT_MS = 27
    STEALTHCHOP = 28
    LUT_ENABLE = 29     # 0/1 apply the 200-step encoder LUT (needs a calibrated table)
    CL_MAX_JERK = 30    # f32 deg/s^3; 0 = auto (CL_MAX_ACCEL / 0.05 s)
    PID_KA = 31         # f32 s; acceleration feedforward v += Ka * a
    BOARD_TYPE = 64     # read-only; 23 on a NEMA 23 board
    SGT = 65            # signed TMC5160 StallGuard2 threshold (sensorless homing)
    TCOOLTHRS = 66      # min speed for StallGuard, deg/s; 0 = off (homing uses the encoder)


#: GCSP parameter IDs used by the NEMA 17 boards only (STALL_THRESHOLD,
#: STANDSTILL_MODE). Never reused on NEMA 23; the firmware answers UNKNOWN.
#: The closed-loop, PID and LUT IDs (11-16, 29-31) are shared with NEMA 17.
RESERVED_PARAM_IDS = frozenset({6, 21})


@dataclass(frozen=True)
class ParamDef:
    """Metadata for one firmware parameter.

    ``fmt`` is a struct format char: ``"I"`` (uint32), ``"i"`` (int32) or
    ``"f"`` (float32). ``minv``/``maxv`` mirror the firmware's sanity range —
    hardware validity only, never a motion-policy clamp. ``read_only``
    parameters answer SET_PARAM with REJECTED.
    """

    param: Param
    fmt: str
    default: Union[int, float]
    minv: float
    maxv: float
    doc: str
    read_only: bool = False

    @property
    def is_float(self) -> bool:
        return self.fmt == "f"

    @property
    def is_signed(self) -> bool:
        return self.fmt == "i"


def _p(param: Param, fmt: str, default, minv, maxv, doc, read_only: bool = False) -> ParamDef:
    return ParamDef(param, fmt, default, minv, maxv, doc, read_only)


# Ranges assume 256 microsteps and the nominal 12 MHz TMC5160 clock:
# VMAX <= 8,388,096 -> ~42,000 deg/s; AMAX <= 65,535 -> ~30,000 deg/s^2.
PARAMS: Dict[Param, ParamDef] = {
    d.param: d
    for d in [
        _p(Param.NODE_ID, "I", 1, 1, 31, "CAN node address"),
        _p(Param.STEPS_PER_REV, "I", 200, 1, 100000, "full steps per motor rev"),
        _p(Param.MICROSTEPS, "I", 256, 1, 256, "TMC5160 microsteps (power of two)"),
        _p(Param.RUN_CURRENT, "I", 50, 1, 100, "run current, percent of 3.06 A rms"),
        _p(Param.HOLD_CURRENT, "I", 20, 0, 100, "standstill current, percent"),
        _p(Param.INVERT_DIR, "I", 0, 0, 1, "invert physical direction (GCONF.SHAFT)"),
        _p(Param.CLOSED_LOOP, "I", 0, 0, 1, "encoder position loop (needs the encoder LUT)"),
        _p(Param.MAX_SPEED, "f", 18000.0, 0.5, 42000.0, "position-move speed, deg/s"),
        _p(Param.ACCELERATION, "f", 1440.0, 0.5, 30000.0, "acceleration, deg/s^2"),
        _p(Param.CL_MAX_SPEED, "f", 18000.0, 0.001, 42000.0, "closed-loop S-curve cruise speed, deg/s"),
        _p(Param.CL_MAX_ACCEL, "f", 1440.0, 0.001, 30000.0, "closed-loop S-curve acceleration, deg/s^2"),
        _p(Param.PID_KP, "f", 10.0, 0.0, 1e6, "closed-loop Kp (v_ff + Ka*a_ff + Kp*(r - enc))"),
        _p(Param.PID_KI, "f", 0.3, 0.0, 1e6, "closed-loop Ki"),
        _p(Param.PID_KD, "f", 0.35, 0.0, 1e6, "closed-loop Kd on measured velocity"),
        _p(Param.PID_TOLERANCE, "f", 0.35, 0.001, 360.0, "settle tolerance, deg"),
        _p(Param.FAST_RATE_HZ, "I", 10, 0, 500, "fast telemetry rate (0 = off)"),
        _p(Param.SLOW_RATE_HZ, "I", 1, 0, 500, "slow telemetry rate (0 = off)"),
        _p(Param.ENABLE_ON_BOOT, "I", 0, 0, 1, "enable driver at power-on"),
        _p(Param.ZERO_ON_BOOT, "I", 0, 0, 1, "zero encoder at power-on"),
        _p(Param.ENDSTOP_ENABLE, "I", 0, 0, 1, "limit input(s) enabled"),
        _p(Param.ENDSTOP_ACTIVE_HIGH, "I", 0, 0, 1, "limit polarity (0 = active low)"),  # both inputs have pull-ups
        _p(Param.ENDSTOP_ACTION, "I", 1, 0, 2, "0 report, 1 stop, 2 stop+zero"),
        _p(Param.HOMING_CURRENT, "I", 0, 0, 100, "current during homing (0 = keep)"),
        _p(Param.HOMING_BACKOFF, "f", 2.0, 0.0, 36000.0, "post-trigger backoff, deg"),
        _p(Param.HOMING_TIMEOUT_MS, "I", 30000, 100, 600000, "homing timeout, ms"),
        _p(Param.STEALTHCHOP, "I", 0, 0, 1, "chopper mode: 0 = SpreadCycle"),
        _p(Param.LUT_ENABLE, "I", 0, 0, 1, "apply the 200-step encoder LUT"),
        _p(Param.CL_MAX_JERK, "f", 0.0, 0.0, 1e9, "closed-loop S-curve jerk, deg/s^3 (0 = auto)"),
        _p(Param.PID_KA, "f", 0.0, 0.0, 1.0, "closed-loop acceleration feedforward, s"),
        _p(Param.BOARD_TYPE, "I", BOARD_TYPE_NEMA23, 0, 255, "board type (read-only)", read_only=True),
        _p(Param.SGT, "i", 0, -64, 63, "TMC5160 StallGuard2 threshold (lower = more sensitive)"),
        _p(Param.TCOOLTHRS, "f", 0.0, 0.0, 42000.0, "min speed for StallGuard/DIAG, deg/s; 0 = StallGuard off"),
    ]
}

PARAMS_BY_NAME: Dict[str, ParamDef] = {d.param.name.lower(): d for d in PARAMS.values()}


def resolve_param(param: Union[Param, int, str]) -> ParamDef:
    """Accept a Param, a numeric ID, or a case-insensitive name."""
    if isinstance(param, str):
        try:
            return PARAMS_BY_NAME[param.lower()]
        except KeyError:
            raise KeyError(f"unknown parameter name: {param!r}") from None
    p = Param(param)
    return PARAMS[p]


def encode_param_value(d: ParamDef, value: Union[int, float, bool]) -> bytes:
    if d.is_float:
        return struct.pack("<f", float(value))
    if d.is_signed:
        return struct.pack("<i", int(value))
    return struct.pack("<I", int(value))


def decode_param_value(d: ParamDef, raw: bytes) -> Union[int, float]:
    if d.is_float:
        return struct.unpack("<f", raw[:4])[0]
    if d.is_signed:
        return struct.unpack("<i", raw[:4])[0]
    return struct.unpack("<I", raw[:4])[0]


# ---------------------------------------------------------------------------
# Frames
# ---------------------------------------------------------------------------

def make_can_id(node_id: int, msg_id: int) -> int:
    if not 0 <= node_id <= MAX_NODE_ID:
        raise ValueError(f"node_id must be 0-{MAX_NODE_ID}, got {node_id}")
    if not 0 <= msg_id <= 63:
        raise ValueError(f"msg_id must be 0-63, got {msg_id}")
    return (node_id << 6) | msg_id


def split_can_id(can_id: int) -> tuple:
    """Return ``(node_id, msg_id)``."""
    return (can_id >> 6) & 0x1F, can_id & 0x3F


@dataclass(frozen=True)
class Frame:
    """One CAN frame as seen on the bus / serial bridge."""

    can_id: int
    rtr: bool = False
    data: bytes = b""

    @property
    def node_id(self) -> int:
        return (self.can_id >> 6) & 0x1F

    @property
    def msg_id(self) -> int:
        return self.can_id & 0x3F

    @staticmethod
    def command(node_id: int, cmd: int, data: bytes = b"") -> "Frame":
        return Frame(make_can_id(node_id, int(cmd)), False, data)

    @staticmethod
    def rtr_request(node_id: int, tel: int) -> "Frame":
        return Frame(make_can_id(node_id, int(tel)), True, b"")

    def __repr__(self) -> str:
        kind = "RTR" if self.rtr else self.data.hex().upper() or "-"
        return f"<Frame node={self.node_id} msg={self.msg_id} {kind}>"


def encode_line(frame: Frame) -> bytes:
    """Serialize a frame to one serial-bridge text line."""
    payload = "" if frame.rtr else frame.data[:8].hex().upper()
    return f"{frame.can_id:X} {1 if frame.rtr else 0} {payload}\n".encode("ascii")


def decode_line(line: Union[str, bytes]) -> Optional[Frame]:
    """Parse one serial-bridge line; returns None for debug/garbled lines.

    USB serial links can drop characters, producing mashed tokens that used to
    parse as ghost node IDs (``100 5100000``). Require an exact ``0|1``
    RTR field and an even-length hex payload of at most 8 bytes.
    """
    if isinstance(line, bytes):
        line = line.decode("ascii", errors="replace")
    line = line.strip()
    if not line or line.startswith("#"):
        return None
    parts = line.split()
    if len(parts) < 2:
        return None
    if parts[1] not in ("0", "1"):
        return None
    payload = parts[2] if len(parts) >= 3 else ""
    if payload and (len(payload) % 2 or len(payload) > 16):
        return None
    try:
        can_id = int(parts[0], 16)
        if not 0 <= can_id <= 0x7FF:
            return None
        data = bytes.fromhex(payload) if payload else b""
    except ValueError:
        return None
    return Frame(can_id, parts[1] == "1", data)
