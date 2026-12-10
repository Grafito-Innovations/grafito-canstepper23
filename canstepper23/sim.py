# Adapted from can_stepper/canstepper/sim.py (grafito-canstepper 0.2.1, commit 30dcde9).
"""Software simulation of NEMA 23 CANStepper nodes (GCSP v1, firmware 1.0).

``SimNetwork`` is a :class:`~canstepper23.transport.base.Transport` whose far
end is a set of :class:`SimNode` objects implementing the NEMA 23 firmware 1.0
command table — no more. It powers the test suite and lets the
examples run without hardware::

    from canstepper23 import CANStepperBus
    from canstepper23.sim import SimNetwork

    bus = CANStepperBus(SimNetwork([1, 2, 3]))
    print(bus.discover(timeout=0.1))

Firmware 1.0 behaviour modelled: HOME supports SET_ZERO, ENDSTOP and
STALLGUARD (sensorless); there is no physical switch or hard stop, so a seek
"finds" home at once and ends HOMING_BACKOFF away from it, as the NEMA 17
simulator; ENDSTOP homing with the limit already active is refused
(Fault.HOMING_SWITCH_ACTIVE); writes to BOARD_TYPE are rejected;
FOLLOW and OTA commands are ignored;
FOLLOW_STATUS and OTA_STATUS are never sent.

Encoder LUT: ``Cmd.LUT`` calibrate answers LUT_DONE at once (peak
``SimNode.lut_peak_deg``) and sets LUT_ENABLE 1, or LUT_FAILED (1 driver off /
e-stopped / STEP/DIR, 2 encoder not OK); enable, disable and clear work as on the
firmware; LUT_STATUS answers on request. The table survives LOAD_DEFAULTS.

Closed loop: active when CLOSED_LOOP is 1, the LUT is applied, the encoder
is OK and the wiring direction has been learned. As on the firmware, the wiring
is learned from the first commanded motion of 6 deg or more since power-on, so
the first move is open loop. A closed-loop move lands on the target whatever
INVERT_DIR or ``motor_reversed`` say (the loop runs on the encoder) and PID_STATUS
then reports 2 (settled, holding). PID_STATUS is sent on request only.

INVERT_DIR reverses the motor, not the encoder: with it set, velocity runs and
position moves turn the shaft the other way (open loop, so a move to +90 from 0
ends with the encoder at -90). ``SimNode.motor_reversed`` models a motor wired
backwards, which needs INVERT_DIR=1.

POSITION is the encoder angle, as on the board. ``SimNode.encoder_ok = False`` models a board whose encoder can't see the magnet
(STATUS ENCODER_OK = 0).

After MOVE_DONE the mode returns to IDLE, as on the firmware. MOVE_REL is
relative to the last target while the node is still at it (the firmware's step
counter equals the target after a completed move); after a velocity run it is
relative to the position.

Simplifications versus real firmware: moves complete instantly (the shaft
teleports to the target and MOVE_DONE fires), velocity mode integrates only
when ``tick()`` is called, no periodic telemetry is sent, ENV and CAN_HEALTH
are fixed values, limit inputs never trigger, and there is no CAN arbitration
or loss.
"""

from __future__ import annotations

import struct
from typing import Dict, Iterable

from .protocol import (
    FLAG_ENABLED,
    FLAG_ENCODER_OK,
    FLAG_ENDSTOP,
    FLAG_ESTOPPED,
    FLAG_HOMED,
    FLAG_MOVING,
    HOMING_DETAIL_UNSUPPORTED,
    PARAMS,
    Cmd,
    Event,
    Fault,
    Frame,
    HomeMethod,
    Mode,
    Param,
    ParamStatus,
    Tel,
    make_can_id,
    split_can_id,
)
from .tmc5160 import percent_to_irun
from .transport.base import Transport

SIM_FW_MAJOR = 1  # NEMA 23 GCSP firmware 1.1 (1.0 + H12 encoder angle-0 fix; F2)
SIM_FW_MINOR = 1
SIM_PROTO = 1

#: Table parameters the phase-1 firmware does not implement yet (answers UNKNOWN).
SIM_PHASE1_UNSUPPORTED_PARAMS: frozenset = frozenset()

_PARAM_IDS = frozenset(int(p) for p in Param)


def _default_params() -> Dict[int, float]:
    return {int(d.param): d.default for d in PARAMS.values()}


class SimNode:
    """One simulated NEMA 23 board running firmware 1.0."""

    def __init__(self, node_id: int, network: "SimNetwork"):
        self._net = network
        self.params: Dict[int, float] = _default_params()
        self.params[int(Param.NODE_ID)] = node_id
        self.nvs: Dict[int, float] = dict(self.params)
        self.position_deg = 0.0
        self.velocity_deg_s = 0.0
        self.target_deg = 0.0
        self.mode = Mode.IDLE
        self.fault = Fault.NONE
        self.enabled = bool(self.params[int(Param.ENABLE_ON_BOOT)])
        self.estopped = False
        self.homed = False
        self.endstop_active = False
        self.limit_a_raw_high = True   # idle level with pull-up
        self.limit_b_raw_high = True
        self.fw_major = SIM_FW_MAJOR
        self.fw_minor = SIM_FW_MINOR
        #: Motor wired so it turns backwards (needs INVERT_DIR=1 to match the encoder).
        self.motor_reversed = False
        #: Encoder sees the magnet (False models a board not mounted on the motor).
        self.encoder_ok = True
        #: SDMODE switch in STEP/DIR: moves are refused with EVENT FAULT 9 (firmware 1.0, F13).
        self.stepdir = False
        #: True while the node is still at the last position target (no velocity
        #: run since); MOVE_REL is then relative to that target.
        self._at_target = True
        #: Encoder LUT stored in flash (P7) and its peak correction, degrees.
        self.lut_valid = False
        self.lut_peak_deg = 0.6
        #: Motor wiring direction learned (first motion of 6 deg or more since power-on).
        self.wiring_learned = False
        self._learn_travel = 0.0
        #: Closed-loop state for PID_STATUS: 0 idle, 1 running, 2 settled, 3 fault.
        self.pid_state = 0

    # -- closed loop -------------------------------------------------------------

    def lut_on(self) -> bool:
        return self.lut_valid and bool(self.params[int(Param.LUT_ENABLE)])

    def closed_loop_available(self) -> bool:
        return (bool(self.params[int(Param.CLOSED_LOOP)]) and self.lut_on()
                and self.encoder_ok and not self.stepdir and self.wiring_learned)

    def _learn(self, travel_deg: float) -> None:
        if self.encoder_ok and not self.wiring_learned:
            self._learn_travel += abs(travel_deg)
            if self._learn_travel >= 6.0:
                self.wiring_learned = True

    def _cl_off(self) -> None:
        self.pid_state = 0

    def _maybe_hold(self) -> None:
        """After a stop or a move: hold on the encoder if closed loop is available."""
        self.pid_state = 2 if self.enabled and self.closed_loop_available() else 0

    # -- direction ---------------------------------------------------------------

    def _direction_sign(self) -> int:
        """+1 if a positive command raises the encoder angle, -1 if it lowers it.

        INVERT_DIR (GCONF.SHAFT) reverses the motor; the encoder is not affected.
        """
        sign = -1 if self.params[int(Param.INVERT_DIR)] else 1
        return -sign if self.motor_reversed else sign

    # -- identity ---------------------------------------------------------------

    @property
    def node_id(self) -> int:
        return int(self.params[int(Param.NODE_ID)])

    # -- frame I/O -----------------------------------------------------------------

    def handle(self, frame: Frame) -> None:
        target, msg_id = split_can_id(frame.can_id)
        if target not in (self.node_id, 0):
            return
        if frame.rtr:
            self._handle_rtr(msg_id)
        elif msg_id < 32:
            self._handle_cmd(msg_id, frame.data)

    def _emit(self, msg_id: int, data: bytes) -> None:
        self._net._emit_from_node(self.node_id, msg_id, data)

    # -- telemetry ---------------------------------------------------------------

    def _status_payload(self) -> bytes:
        flags = FLAG_ENCODER_OK if self.encoder_ok else 0
        if self.enabled:
            flags |= FLAG_ENABLED
        if self.mode == Mode.VELOCITY and self.velocity_deg_s != 0.0:
            flags |= FLAG_MOVING
        if self.homed:
            flags |= FLAG_HOMED
        if self.estopped:
            flags |= FLAG_ESTOPPED
        if self.endstop_active:
            flags |= FLAG_ENDSTOP
        diag = 0
        if self.limit_a_raw_high:
            diag |= 0x01
        if self.limit_b_raw_high:
            diag |= 0x02
        if self.params[int(Param.ENDSTOP_ENABLE)]:
            diag |= 0x04
        if self.params[int(Param.ENDSTOP_ACTIVE_HIGH)]:
            diag |= 0x08
        if self.stepdir:
            diag |= 0x10
        return bytes(
            [flags, int(self.mode), int(self.fault),
             self.fw_major, self.fw_minor, SIM_PROTO, self.node_id, diag]
        )

    def _driver_payload(self) -> bytes:
        moving = self.mode == Mode.VELOCITY and self.velocity_deg_s != 0.0
        flags_a = 0x01                       # SPI OK
        flags_b = 0x00 if moving else 0x40   # standstill; bits 1-4 always 0 on TMC5160
        pct = self.params[int(Param.RUN_CURRENT if moving else Param.HOLD_CURRENT)]
        cs = percent_to_irun(float(pct)) if self.enabled else 0
        return struct.pack("<HBBBBH", 250, flags_a, flags_b, 0x00, cs, 100)

    def _handle_rtr(self, msg_id: int) -> None:
        if msg_id == Tel.STATUS:
            self._emit(Tel.STATUS, self._status_payload())
        elif msg_id == Tel.POSITION:
            self._emit(Tel.POSITION, struct.pack("<d", self.position_deg))
        elif msg_id == Tel.MOTION:
            err = self.target_deg - self.position_deg if self.mode == Mode.POSITION else 0.0
            self._emit(Tel.MOTION, struct.pack("<ff", self.velocity_deg_s, err))
        elif msg_id == Tel.TARGET:
            self._emit(Tel.TARGET, struct.pack("<d", self.target_deg))
        elif msg_id == Tel.ENC_COUNTS:
            counts = int(round(self.position_deg / 360.0 * 16384))
            self._emit(Tel.ENC_COUNTS, struct.pack("<q", counts))
        elif msg_id == Tel.DRIVER:
            self._emit(Tel.DRIVER, self._driver_payload())
        elif msg_id == Tel.ENV:
            self._emit(Tel.ENV, struct.pack("<ff", 42.0, 24.0))
        elif msg_id == Tel.CAN_HEALTH:
            self._emit(Tel.CAN_HEALTH, struct.pack("<BBBBHH", 1, 0, 0, 0, 0, 0))
        elif msg_id == Tel.LUT_STATUS:
            peak = self.lut_peak_deg if self.lut_valid else 0.0
            self._emit(Tel.LUT_STATUS, struct.pack(
                "<BBHf", int(self.lut_valid), int(self.lut_on()), 200, peak))
        elif msg_id == Tel.PID_STATUS:
            self._emit(Tel.PID_STATUS, struct.pack("<BBf", self.pid_state, 0, 0.0))
        # FOLLOW_STATUS, OTA_STATUS: not implemented on NEMA 23

    def _event(self, event: Event, detail: int = 0, data: float = 0.0) -> None:
        self._emit(Tel.EVENT, struct.pack("<BBf", int(event), detail, data))

    # -- commands -----------------------------------------------------------------

    def _handle_cmd(self, msg_id: int, d: bytes) -> None:
        if msg_id == Cmd.PING:
            self._emit(Tel.STATUS, self._status_payload())
        elif msg_id == Cmd.ESTOP:
            self.enabled = False
            self.estopped = True
            self.velocity_deg_s = 0.0
            self.mode = Mode.IDLE
            self._cl_off()
            self._event(Event.ESTOP, 0, self.position_deg)
            self._emit(Tel.STATUS, self._status_payload())
        elif msg_id == Cmd.STOP:
            self.velocity_deg_s = 0.0
            self.mode = Mode.IDLE
            self._maybe_hold()
        elif msg_id == Cmd.ENABLE and len(d) >= 1:
            self.enabled = d[0] != 0
            if self.enabled:
                self.estopped = False
                self._maybe_hold()
            else:
                self.velocity_deg_s = 0.0
                self.mode = Mode.IDLE
                self._cl_off()
            self._emit(Tel.STATUS, self._status_payload())
        elif msg_id == Cmd.MOVE_ABS and len(d) >= 8:
            self._move(struct.unpack("<d", d[:8])[0])
        elif msg_id == Cmd.MOVE_REL and len(d) >= 8:
            at_target = self.mode == Mode.POSITION or self._at_target
            base = self.target_deg if at_target else self.position_deg
            self._move(base + struct.unpack("<d", d[:8])[0])
        elif msg_id == Cmd.MOVE_VEL and len(d) >= 4:
            if self.stepdir:
                self._event(Event.FAULT, int(Fault.STEP_DIR), self.position_deg)
            elif self.enabled and not self.estopped:
                self.velocity_deg_s = struct.unpack("<f", d[:4])[0]
                self.mode = Mode.VELOCITY if self.velocity_deg_s else Mode.IDLE
                if self.velocity_deg_s:
                    self._at_target = False
                    self._cl_off()   # velocity runs are open loop
        elif msg_id == Cmd.SET_ZERO:
            self.position_deg = 0.0
            self.target_deg = 0.0
            self.velocity_deg_s = 0.0
            self.mode = Mode.IDLE
            self._at_target = True
        elif msg_id == Cmd.SET_POSITION and len(d) >= 8:
            self.position_deg = struct.unpack("<d", d[:8])[0]
            self.target_deg = self.position_deg
            self.velocity_deg_s = 0.0
            self.mode = Mode.IDLE
            self._at_target = True
        elif msg_id == Cmd.HOME and len(d) >= 6:
            self._home(d[0], struct.unpack("<b", d[1:2])[0])
        elif msg_id == Cmd.SET_PARAM and len(d) >= 5:
            self._set_param(d[0], d[1:5])
        elif msg_id == Cmd.GET_PARAM and len(d) >= 1:
            self._get_param(d[0])
        elif msg_id == Cmd.SAVE_CONFIG:
            self.nvs = dict(self.params)
        elif msg_id == Cmd.LOAD_DEFAULTS:
            keep = self.node_id
            self.params = _default_params()
            self.params[int(Param.NODE_ID)] = keep
            self.nvs = dict(self.params)
            if not self.closed_loop_available():
                self._cl_off()
        elif msg_id == Cmd.LUT and len(d) >= 1:
            self._lut(d[0])
        # FOLLOW, FOLLOW_SYNC, OTA_*: not implemented on NEMA 23

    def _lut(self, action: int) -> None:
        if action == 0:                                 # calibrate
            if not self.enabled or self.estopped or self.stepdir:
                self._event(Event.LUT_FAILED, 1, 0.0)
            elif not self.encoder_ok:
                self._event(Event.LUT_FAILED, 2, 0.0)
            else:
                # The shaft turns one revolution each way and ends where it started.
                self.lut_valid = True
                self.params[int(Param.LUT_ENABLE)] = 1
                self.wiring_learned = True   # a full turn of steps teaches it too
                self._maybe_hold()
                self._event(Event.LUT_DONE, 0, self.lut_peak_deg)
        elif action in (1, 2):
            self.params[int(Param.LUT_ENABLE)] = 1 if action == 1 else 0
            if not self.closed_loop_available():
                self._cl_off()
        elif action == 3:
            self.params[int(Param.LUT_ENABLE)] = 0
            self.lut_valid = False
            self._cl_off()

    def _move(self, target: float) -> None:
        if self.stepdir:
            self._event(Event.FAULT, int(Fault.STEP_DIR), self.position_deg)
            return
        if not self.enabled or self.estopped:
            return  # the firmware ignores the move
        was_running = self.mode == Mode.VELOCITY and self.velocity_deg_s != 0.0
        self.mode = Mode.POSITION
        self.target_deg = target
        if self.closed_loop_available() and not was_running:
            # Closed loop: the S-curve runs on the encoder and lands on the target.
            self.position_deg = target
        else:
            # Open loop, instantaneous: the shaft travels the commanded distance from
            # where it is, in the direction set by INVERT_DIR. With the direction
            # matched (sign +1) it lands on the target.
            travel = target - self.position_deg
            self.position_deg += self._direction_sign() * travel
            self._learn(travel)
        self._maybe_hold()
        self.velocity_deg_s = 0.0
        self._at_target = True
        self._emit(Tel.POSITION, struct.pack("<d", self.position_deg))
        self._event(Event.MOVE_DONE, 0, self.position_deg)
        self.mode = Mode.IDLE   # move complete, as on the firmware

    def _home(self, method: int, direction: int = -1) -> None:
        if not self.enabled or self.estopped:
            return
        if method > HomeMethod.STALLGUARD:
            self._event(Event.HOMING_FAILED, HOMING_DETAIL_UNSUPPORTED, self.position_deg)
            return
        if method == HomeMethod.ENDSTOP and self.endstop_active:
            # As the firmware: refuse to "find" a switch that is already active.
            self.mode = Mode.IDLE
            self.fault = Fault.HOMING_SWITCH_ACTIVE
            self._event(Event.HOMING_FAILED, int(method), self.position_deg)
            return
        if method == HomeMethod.SET_ZERO:
            self.position_deg = 0.0
        else:
            backoff = float(self.params[int(Param.HOMING_BACKOFF)])
            self.position_deg = backoff * (1.0 if direction < 0 else -1.0)
        self.target_deg = self.position_deg
        self.velocity_deg_s = 0.0
        self.homed = True
        self.mode = Mode.IDLE
        self._at_target = True
        self._event(Event.HOMING_DONE, int(method), self.position_deg)

    def _param_supported(self, pid: int) -> bool:
        return pid in _PARAM_IDS and pid not in SIM_PHASE1_UNSUPPORTED_PARAMS

    def _set_param(self, pid: int, raw: bytes) -> None:
        if not self._param_supported(pid):
            self._emit(Tel.PARAM, struct.pack("<BB4s", pid, int(ParamStatus.UNKNOWN), b"\0" * 4))
            return
        pdef = PARAMS[Param(pid)]
        fmt = {"f": "<f", "i": "<i"}.get(pdef.fmt, "<I")
        value = struct.unpack(fmt, raw)[0]
        ok = (not pdef.read_only) and pdef.minv <= float(value) <= pdef.maxv
        if pdef.param == Param.MICROSTEPS:
            v = int(value)
            ok = ok and v > 0 and (v & (v - 1)) == 0
        if not ok:
            self._emit(
                Tel.PARAM,
                bytes([pid, int(ParamStatus.REJECTED)]) + raw[:4],
            )
            return
        self.params[pid] = value
        if pid in (int(Param.CLOSED_LOOP), int(Param.LUT_ENABLE)) and not self.closed_loop_available():
            self._cl_off()   # switched off: the hold ends
        self._emit(Tel.PARAM, bytes([pid, int(ParamStatus.OK)]) + raw[:4])

    def _get_param(self, pid: int) -> None:
        if not self._param_supported(pid):
            self._emit(Tel.PARAM, bytes([pid, int(ParamStatus.UNKNOWN)]) + b"\0" * 4)
            return
        pdef = PARAMS[Param(pid)]
        value = self.params[pid]
        if pdef.is_float:
            raw = struct.pack("<f", float(value))
        elif pdef.is_signed:
            raw = struct.pack("<i", int(value))
        else:
            raw = struct.pack("<I", int(value))
        self._emit(Tel.PARAM, bytes([pid, int(ParamStatus.OK)]) + raw)

    # -- time ------------------------------------------------------------------------

    def tick(self, dt: float) -> None:
        """Advance velocity-mode motion by ``dt`` seconds."""
        if self.mode == Mode.VELOCITY and self.enabled and not self.estopped:
            self.position_deg += self._direction_sign() * self.velocity_deg_s * dt
            self._learn(self.velocity_deg_s * dt)
            self._emit(Tel.POSITION, struct.pack("<d", self.position_deg))


class SimNetwork(Transport):
    """Transport whose bus is populated by :class:`SimNode` objects."""

    def __init__(self, node_ids: Iterable[int] = (1,)):
        super().__init__()
        self.nodes: Dict[int, SimNode] = {}
        for nid in node_ids:
            self.add_node(nid)

    def add_node(self, node_id: int) -> SimNode:
        node = SimNode(node_id, self)
        self.nodes[node_id] = node
        return node

    def node(self, node_id: int) -> SimNode:
        return self.nodes[node_id]

    def tick(self, dt: float) -> None:
        """Advance all velocity-mode nodes by ``dt`` seconds."""
        for node in list(self.nodes.values()):
            node.tick(dt)

    # -- Transport interface -----------------------------------------------------

    def send(self, frame: Frame) -> None:
        for node in list(self.nodes.values()):
            node.handle(frame)

    def close(self) -> None:
        pass

    # -- called by SimNode ----------------------------------------------------------

    def _emit_from_node(self, node_id: int, msg_id: int, data: bytes) -> None:
        frame = Frame(make_can_id(node_id, msg_id), False, data)
        # Other nodes see the frame too.
        for node in list(self.nodes.values()):
            if node.node_id != node_id:
                node.handle(frame)
        self._deliver(frame)
