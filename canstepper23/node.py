# Adapted from can_stepper/canstepper/node.py (grafito-canstepper 0.2.1, commit 30dcde9).
"""StepperNode — the command/telemetry surface of one NEMA 23 board."""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass
from typing import Optional, Tuple, Union

from .exceptions import (
    EndstopHit,
    EStopActive,
    HomingFailed,
    LimitViolation,
    NodeFault,
    NotSupported,
    ParamRejected,
    RequestTimeout,
    UnknownParam,
)
from .protocol import (
    HOMING_DETAIL_UNSUPPORTED,
    MOTION_EVENTS,
    Cmd,
    EndstopAction,
    Event,
    Fault,
    HomeMethod,
    LutAction,
    Param,
    ParamStatus,
    Tel,
    decode_param_value,
    encode_param_value,
    resolve_param,
)
from .telemetry import (
    CanHealth,
    DriverStatus,
    LutStatus,
    NodeState,
    NodeStatus,
    PidStatus,
)

_HOME_METHODS = {
    "set_zero": HomeMethod.SET_ZERO,
    "endstop": HomeMethod.ENDSTOP,
    "stallguard": HomeMethod.STALLGUARD,
    "sensorless": HomeMethod.STALLGUARD,
}

#: Default host-side speed ceiling for ``run()`` and ``MAX_SPEED``: 3000 rpm, checked
#: against the encoder on NEMA 23 hardware (31 V, no load, 50 % run current): closed-loop
#: moves land within 0.003 deg.
DEFAULT_MAX_SPEED_DEG_S = 18000.0

#: Default acceleration cap for :meth:`StepperNode.configure_closed_loop_speed` (deg/s^2):
#: verified at 3000 rpm closed loop, 50 % current; 15000 stalled during the cruise.
DEFAULT_CL_ACCEL_CAP_DEG_S2 = 6000.0


@dataclass
class SpeedLimits:
    """Host-side speed policy for one node (degrees/second).

    These are *your* limits enforced by the library before a command is
    sent; the firmware itself applies no motion clamps. They apply to
    ``run()`` velocities and to the ``MAX_SPEED`` cruise speed of position
    moves. Each :class:`StepperNode` starts with ``max_speed`` = 4800 deg/s
    (3000 rpm, encoder-verified); use ``node.set_speed_limits()`` to change or
    clear it.
    """

    min_speed: Optional[float] = None
    max_speed: Optional[float] = None

    def check(self, speed_deg_s: float) -> None:
        mag = abs(speed_deg_s)
        if mag == 0.0:
            return
        if self.max_speed is not None and mag > self.max_speed:
            raise LimitViolation(
                f"requested {mag:.3f} deg/s exceeds max_speed {self.max_speed:.3f}"
            )
        if self.min_speed is not None and mag < self.min_speed:
            raise LimitViolation(
                f"requested {mag:.3f} deg/s is below min_speed {self.min_speed:.3f}"
            )


class StepperNode:
    """High-level interface to a single NEMA 23 CANStepper board.

    Configuration setters return ``self`` so calls can be chained::

        node.set_run_current(50).set_microsteps(256).enable()
    """

    def __init__(self, bus, node_id: int):
        self._bus = bus
        self.node_id = node_id
        self.limits = SpeedLimits(max_speed=DEFAULT_MAX_SPEED_DEG_S)
        #: default timeout for request/verify round-trips, seconds
        self.timeout = 1.0

    # -- cached state ----------------------------------------------------------

    @property
    def state(self) -> NodeState:
        """Last-known telemetry (never touches the bus; check ``.age()``)."""
        with self._bus._lock:
            st = self._bus.states.get(self.node_id)
            if st is None:
                st = self._bus.states[self.node_id] = NodeState(self.node_id)
            return st

    # -- power / safety ----------------------------------------------------------

    def enable(self) -> "StepperNode":
        """Energize the driver (also clears an e-stop latch)."""
        self._cmd(Cmd.ENABLE, struct.pack("<B", 1))
        return self

    def disable(self) -> "StepperNode":
        """De-energize the driver (the shaft can move freely)."""
        self._cmd(Cmd.ENABLE, struct.pack("<B", 0))
        return self

    def estop(self) -> "StepperNode":
        """EMERGENCY STOP: instant halt + driver disable, latched until
        ``enable()`` is called again."""
        self._cmd(Cmd.ESTOP)
        return self

    def stop(self) -> "StepperNode":
        """Controlled stop using the configured deceleration; stays enabled."""
        self._cmd(Cmd.STOP)
        return self

    def ping(self, timeout: Optional[float] = None) -> NodeStatus:
        """Round-trip liveness check; returns the node's status."""
        payload = self._bus.request(
            self.node_id, Tel.STATUS, timeout or self.timeout
        )
        return NodeStatus.decode(payload)

    # -- motion --------------------------------------------------------------------

    def move_to(
        self,
        degrees: float,
        blocking: bool = False,
        timeout: float = 30.0,
    ) -> "StepperNode":
        """Absolute move in degrees. With ``blocking=True`` waits for the
        firmware's move-done event; raises :class:`NodeFault` on fault and
        :class:`EndstopHit` if a limit switch stopped the move."""
        self._guard_motion()
        if blocking:
            with self._bus.arm_events(self.node_id, MOTION_EVENTS) as waiter:
                self._cmd(Cmd.MOVE_ABS, struct.pack("<d", float(degrees)))
                self._wait_motion_event(waiter, timeout, "move")
        else:
            self._cmd(Cmd.MOVE_ABS, struct.pack("<d", float(degrees)))
        return self

    def move_by(
        self,
        degrees: float,
        blocking: bool = False,
        timeout: float = 30.0,
    ) -> "StepperNode":
        """Relative move in degrees (relative to the active target if any).
        Blocking: as :meth:`move_to`."""
        self._guard_motion()
        if blocking:
            with self._bus.arm_events(self.node_id, MOTION_EVENTS) as waiter:
                self._cmd(Cmd.MOVE_REL, struct.pack("<d", float(degrees)))
                self._wait_motion_event(waiter, timeout, "move")
        else:
            self._cmd(Cmd.MOVE_REL, struct.pack("<d", float(degrees)))
        return self

    def run(self, deg_per_sec: float) -> "StepperNode":
        """Continuous rotation at the given signed velocity (deg/s)."""
        self._guard_motion()
        self.limits.check(deg_per_sec)
        self._cmd(Cmd.MOVE_VEL, struct.pack("<f", float(deg_per_sec)))
        return self

    def set_zero(self) -> "StepperNode":
        """Stop and define the current shaft position as 0 degrees."""
        self._cmd(Cmd.SET_ZERO)
        return self

    def set_logical_position(self, degrees: float) -> "StepperNode":
        """Relabel the current shaft position without physically moving it.

        This is useful for aligning coordinate systems on two motors that are
        already mechanically coupled. The encoder offset and internal step
        counter are re-anchored to ``degrees``.
        """
        self._cmd(Cmd.SET_POSITION, struct.pack("<d", float(degrees)))
        return self

    def home(
        self,
        method: Union[str, HomeMethod] = HomeMethod.ENDSTOP,
        direction: int = -1,
        speed_deg_s: float = 30.0,
        blocking: bool = True,
        timeout: float = 60.0,
    ) -> "StepperNode":
        """Run the firmware homing routine.

        ``method``: ``"set_zero"`` | ``"endstop"`` | ``"stallguard"`` (or a
        :class:`HomeMethod`), as on the NEMA 17 boards:

        * ``set_zero``: the current position becomes 0.
        * ``endstop``: run at ``speed_deg_s`` in ``direction`` until a limit
          input is active (PB4 per ``ENDSTOP_ACTIVE_HIGH``, PB5 NPN active low),
          set 0 there, then back off ``HOMING_BACKOFF`` degrees. Refused
          (``Fault.HOMING_SWITCH_ACTIVE``) if the limit is already active.
        * ``stallguard`` / ``sensorless``: run into a hard stop; the encoder
          sees the shaft stop (or the TMC5160 StallGuard2 flag, if
          ``TCOOLTHRS`` > 0). Use a low ``HOMING_CURRENT``.

        Homing runs open loop. Current/backoff/timeout come from the node
        parameters (``homing_current``, ``homing_backoff``,
        ``homing_timeout_ms``); a timeout sets ``Fault.HOMING_TIMEOUT``.
        Raises :class:`HomingFailed` with the reason.
        """
        self._guard_motion()
        if isinstance(method, str):
            try:
                method = _HOME_METHODS[method.lower()]
            except KeyError:
                raise ValueError(
                    f"unknown homing method {method!r}; "
                    f"use one of {sorted(_HOME_METHODS)}"
                ) from None
        payload = struct.pack(
            "<Bbf", int(method), 1 if direction >= 0 else -1, float(speed_deg_s)
        )
        if not blocking:
            self._cmd(Cmd.HOME, payload)
            return self
        with self._bus.arm_events(
            self.node_id,
            [Event.HOMING_DONE, Event.HOMING_FAILED, Event.FAULT, Event.ESTOP],
        ) as waiter:
            self._cmd(Cmd.HOME, payload)
            hit = waiter.wait(timeout)
        if hit is None:
            raise RequestTimeout(self.node_id, "homing completion", timeout)
        event, detail, _data = hit
        if event != Event.HOMING_DONE:
            if event == Event.HOMING_FAILED and detail == HOMING_DETAIL_UNSUPPORTED:
                raise HomingFailed(
                    self.node_id,
                    detail,
                    f"node {self.node_id}: homing method {HomeMethod(int(method)).name.lower()} "
                    f"not supported by this firmware",
                )
            reason = event.name
            try:
                fault = self.get_status(timeout=0.5).fault
                if fault != Fault.NONE:
                    reason += f", fault {fault.name}"
            except Exception:
                pass
            raise HomingFailed(
                self.node_id, detail, f"node {self.node_id}: homing failed ({reason})"
            )
        return self

    def wait_settled(self, timeout: float = 30.0, poll: float = 0.02) -> "StepperNode":
        """Poll cached PID/status telemetry until the axis reports settled.

        In closed loop the firmware sends PID_STATUS at the fast telemetry rate;
        a PID state older than 0.5 s (closed loop since switched off) is ignored
        and STATUS decides instead.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            pid = self.state.pid
            if pid is not None and self.state.age("pid") > 0.5:
                pid = None
            if pid is not None:
                if pid.state == 3:
                    raise NodeFault(self.node_id, int(pid.fault))
                if pid.state == 2:
                    return self
            status = self.state.status
            if status is not None and not status.moving and pid is None:
                return self
            time.sleep(poll)
        raise RequestTimeout(self.node_id, "settle", timeout)

    # -- parameters ----------------------------------------------------------------

    def set_param(
        self,
        param: Union[Param, int, str],
        value: Union[int, float, bool],
        timeout: Optional[float] = None,
    ) -> "StepperNode":
        """Set one firmware parameter and verify the node's acknowledgement.

        Raises :class:`ParamRejected` / :class:`UnknownParam` if the node
        refuses the value (its sanity range mirrors ``protocol.PARAMS``).
        ``MAX_SPEED`` and ``CL_MAX_SPEED`` are also checked against the host-side
        :class:`SpeedLimits` (raises :class:`LimitViolation`, nothing is sent).
        """
        d = resolve_param(param)
        if d.param in (Param.MAX_SPEED, Param.CL_MAX_SPEED):
            self.limits.check(float(value))
        payload = bytes([int(d.param)]) + encode_param_value(d, value)
        reply = self._bus.request_param_frame(
            self.node_id, Cmd.SET_PARAM, payload, int(d.param),
            timeout or self.timeout,
        )
        status = reply[1]
        if status == ParamStatus.UNKNOWN:
            raise UnknownParam(f"node {self.node_id}: unknown param {d.param.name}")
        if status == ParamStatus.REJECTED:
            raise ParamRejected(
                f"node {self.node_id}: rejected {d.param.name}={value!r} "
                f"(valid {d.minv}..{d.maxv}{', read-only' if d.read_only else ''})"
            )
        return self

    def get_param(
        self,
        param: Union[Param, int, str],
        timeout: Optional[float] = None,
    ) -> Union[int, float]:
        """Read one firmware parameter."""
        d = resolve_param(param)
        reply = self._bus.request_param_frame(
            self.node_id, Cmd.GET_PARAM, bytes([int(d.param)]), int(d.param),
            timeout or self.timeout,
        )
        if reply[1] == ParamStatus.UNKNOWN:
            raise UnknownParam(f"node {self.node_id}: unknown param {d.param.name}")
        return decode_param_value(d, reply[2:6])

    def save_config(self) -> "StepperNode":
        """Persist the whole parameter table to the node's flash (applied at
        every power-on)."""
        self._cmd(Cmd.SAVE_CONFIG)
        return self

    def load_defaults(self) -> "StepperNode":
        """Factory-reset all parameters (the node keeps its ID)."""
        self._cmd(Cmd.LOAD_DEFAULTS)
        return self

    def get_board_type(self, timeout: Optional[float] = None) -> int:
        """Read ``Param.BOARD_TYPE`` (23 on a NEMA 23 board)."""
        return int(self.get_param(Param.BOARD_TYPE, timeout))

    # -- named convenience setters ---------------------------------------------------

    # -- encoder LUT (firmware 1.0 P7) --------------------------------------------

    def calibrate_encoder_lut(
        self,
        blocking: bool = True,
        timeout: float = 90.0,
    ) -> "StepperNode":
        """Run the firmware's 200-step encoder LUT calibration.

        The shaft turns one revolution forward and one back, stopping at every
        full step; the firmware averages both directions, stores the table in
        flash and enables it (``LUT_ENABLE`` 1). Takes about 45 s. The shaft must
        be free to turn and unloaded. Requires the driver enabled, the board
        mounted on the motor (ENCODER_OK) and the SDMODE switch off.
        """
        self._guard_motion()
        payload = bytes([int(LutAction.CALIBRATE)])
        if not blocking:
            self._cmd(Cmd.LUT, payload)
            return self
        with self._bus.arm_events(
            self.node_id,
            [Event.LUT_DONE, Event.LUT_FAILED, Event.FAULT, Event.ESTOP],
        ) as waiter:
            self._cmd(Cmd.LUT, payload)
            hit = waiter.wait(timeout)
        if hit is None:
            raise RequestTimeout(self.node_id, "encoder LUT calibration", timeout)
        event, detail, _data = hit
        if event == Event.LUT_FAILED:
            why = {
                1: "driver not enabled, e-stopped, moving, or SDMODE in STEP/DIR",
                2: "encoder not OK or sample failed (board mounted over the magnet?)",
                3: "steps implausible (shaft not stepping, slipping, or loaded)",
                4: "calibration already running",
            }.get(int(detail), f"reason {detail}")
            raise NodeFault(
                self.node_id,
                int(detail),
                f"node {self.node_id}: LUT calibration failed: {why}",
            )
        if event == Event.FAULT:
            raise NodeFault(self.node_id, detail)
        if event == Event.ESTOP:
            raise EStopActive(f"node {self.node_id} e-stopped during LUT calibration")
        return self

    def set_lut_enabled(self, enabled: bool) -> "StepperNode":
        """Apply or bypass a previously calibrated encoder LUT."""
        action = LutAction.ENABLE if enabled else LutAction.DISABLE
        self._cmd(Cmd.LUT, bytes([int(action)]))
        return self

    def clear_encoder_lut(self) -> "StepperNode":
        """Erase the stored encoder LUT and disable it."""
        self._cmd(Cmd.LUT, bytes([int(LutAction.CLEAR)]))
        return self

    def get_lut_status(self, timeout: Optional[float] = None) -> LutStatus:
        """Whether a 200-step encoder LUT is stored (valid) and applied (enabled)."""
        return LutStatus.decode(self._req(Tel.LUT_STATUS, timeout))

    def set_node_id(self, new_id: int, save: bool = True) -> "StepperNode":
        """Re-address the node (optionally persisting immediately).

        Firmware applies ``NODE_ID`` *before* sending the PARAM acknowledgement,
        so the ACK is emitted under the **new** CAN id. Waiting on the old id
        (as a normal ``set_param`` does) therefore times out. We fire SET_PARAM
        without that wait, then SAVE_CONFIG addressed to the new id.
        """
        nid = int(new_id)
        if not 1 <= nid <= 31:
            raise ValueError(f"node_id must be 1-31, got {nid}")
        d = resolve_param(Param.NODE_ID)
        payload = bytes([int(d.param)]) + encode_param_value(d, nid)
        old_id = self.node_id
        self._bus.send_command(old_id, Cmd.SET_PARAM, payload)
        time.sleep(0.05)
        self.node_id = nid
        if save:
            self._cmd(Cmd.SAVE_CONFIG)
        with self._bus._lock:
            self._bus._nodes.pop(old_id, None)
            self._bus._nodes[nid] = self
        return self

    def set_microsteps(self, microsteps: int) -> "StepperNode":
        """Microstepping (power of two, 1-256; NEMA 23 default 256)."""
        return self.set_param(Param.MICROSTEPS, microsteps)

    def set_steps_per_rev(self, steps: int) -> "StepperNode":
        """Full steps per motor revolution (200 for a 1.8 deg motor)."""
        return self.set_param(Param.STEPS_PER_REV, steps)

    def set_run_current(self, percent: int) -> "StepperNode":
        """Motor run current as percent of the TMC5160 full scale
        (3.06 A rms with the board's 75 mΩ sense resistors)."""
        return self.set_param(Param.RUN_CURRENT, percent)

    def set_hold_current(self, percent: int) -> "StepperNode":
        """Standstill (hold) current as percent of the driver full scale."""
        return self.set_param(Param.HOLD_CURRENT, percent)

    def set_direction(self, inverted: bool) -> "StepperNode":
        """Invert the motor's physical rotation direction."""
        return self.set_param(Param.INVERT_DIR, 1 if inverted else 0)

    def set_max_speed(self, deg_per_sec: float) -> "StepperNode":
        """Cruise speed used by position moves (``MAX_SPEED``).

        Checked against the node's :class:`SpeedLimits` (default 18000 deg/s)
        before anything is sent; ``set_speed_limits()`` with no arguments
        removes the cap.
        """
        return self.set_param(Param.MAX_SPEED, deg_per_sec)

    def set_acceleration(self, deg_per_sec2: float) -> "StepperNode":
        """Acceleration/deceleration ramp for position moves (``ACCELERATION``)."""
        return self.set_param(Param.ACCELERATION, deg_per_sec2)

    # -- closed loop (firmware 1.0 P8) -------------------------------------------

    def set_closed_loop(
        self,
        enabled: bool = True,
        max_speed: Optional[float] = None,
        max_accel: Optional[float] = None,
    ) -> "StepperNode":
        """Run position moves on the encoder (``CLOSED_LOOP``).

        Closed loop needs a calibrated encoder LUT (:meth:`calibrate_encoder_lut`)
        and runs after the first open-loop move since power-on (the firmware
        learns the motor wiring direction from it). Until then moves stay open
        loop. After a closed-loop move the node holds the target on the encoder.
        Optionally sets the S-curve cruise speed and acceleration.
        """
        self.set_param(Param.CLOSED_LOOP, 1 if enabled else 0)
        if max_speed is not None:
            self.set_param(Param.CL_MAX_SPEED, max_speed)
        if max_accel is not None:
            self.set_param(Param.CL_MAX_ACCEL, max_accel)
        return self

    def set_cl_max_speed(self, deg_per_sec: float) -> "StepperNode":
        """Closed-loop S-curve cruise speed (``CL_MAX_SPEED``; the lower of this
        and ``MAX_SPEED`` applies). Checked against :class:`SpeedLimits`."""
        return self.set_param(Param.CL_MAX_SPEED, deg_per_sec)

    def set_cl_max_accel(self, deg_per_sec2: float) -> "StepperNode":
        """Closed-loop S-curve acceleration (``CL_MAX_ACCEL``, default 1440 deg/s^2)."""
        return self.set_param(Param.CL_MAX_ACCEL, deg_per_sec2)

    def set_pid(
        self,
        kp: float,
        ki: float,
        kd: float,
        tolerance_deg: Optional[float] = None,
        ka: Optional[float] = None,
    ) -> "StepperNode":
        """Closed-loop tracking gains (trim around the S-curve feedforward).

        The firmware drives ``v = v_ff + Ka*a_ff + Kp*e + Ki*integral(e) +
        Kd*(v_ff - v_measured)`` with ``e`` the encoder error in degrees.
        """
        self.set_param(Param.PID_KP, kp)
        self.set_param(Param.PID_KI, ki)
        self.set_param(Param.PID_KD, kd)
        if ka is not None:
            self.set_param(Param.PID_KA, ka)
        if tolerance_deg is not None:
            self.set_param(Param.PID_TOLERANCE, tolerance_deg)
        return self

    def configure_closed_loop_speed(
        self,
        cruise_deg_s: float,
        *,
        accel_deg_s2: Optional[float] = None,
        accel_factor: float = 4.0,
        run_current: Optional[int] = None,
        microsteps: Optional[int] = None,
        stealthchop: bool = False,
        kp: float = 10.0,
        ki: float = 0.3,
        kd: float = 0.35,
        ka: float = 0.0,
        tolerance_deg: float = 0.35,
        persist: bool = False,
    ) -> "StepperNode":
        """One-shot setup for closed-loop position moves (same as NEMA 17).

        Sets ``CL_MAX_SPEED``/``MAX_SPEED`` to ``cruise_deg_s`` and
        ``CL_MAX_ACCEL``/``ACCELERATION`` to ``accel_deg_s2`` (default
        ``cruise_deg_s * accel_factor``, capped at 6000 deg/s^2, the value verified at
        3000 rpm), enables closed loop, loads the gains,
        and optionally the run current, microsteps and StealthChop.
        ``persist=True`` saves to flash.
        """
        cruise = float(cruise_deg_s)
        if cruise <= 0:
            raise ValueError("cruise_deg_s must be > 0")
        self.limits.check(cruise)   # before anything is sent
        accel = (float(accel_deg_s2) if accel_deg_s2 is not None
                 else min(cruise * float(accel_factor), DEFAULT_CL_ACCEL_CAP_DEG_S2))
        if run_current is not None:
            self.set_run_current(int(run_current))
        if microsteps is not None:
            self.set_microsteps(int(microsteps))
        self.set_stealthchop(bool(stealthchop))
        (self.set_closed_loop(True)
         .set_cl_max_speed(cruise)
         .set_cl_max_accel(accel)
         .set_max_speed(cruise)
         .set_acceleration(accel)
         .set_pid(kp, ki, kd, tolerance_deg=tolerance_deg, ka=ka))
        if persist:
            self.save_config()
        return self

    def set_speed_limits(
        self,
        min_speed: Optional[float] = None,
        max_speed: Optional[float] = None,
    ) -> "StepperNode":
        """Host-side speed policy (see :class:`SpeedLimits`), applied to
        ``run()`` and to ``MAX_SPEED`` (``set_max_speed()`` / ``set_param``).

        Calling it with no arguments clears both limits, including the
        18000 deg/s default.
        """
        self.limits = SpeedLimits(min_speed, max_speed)
        return self

    def set_stallguard_threshold(self, sgt: int) -> "StepperNode":
        """TMC5160 StallGuard2 threshold SGT (-64..63; lower = more sensitive).

        Phase-2 feature: phase-1 firmware answers UNKNOWN, so this raises
        :class:`UnknownParam`.
        """
        return self.set_param(Param.SGT, int(sgt))

    def set_stealthchop(self, enabled: bool = True) -> "StepperNode":
        """StealthChop on/off. Firmware 1.0 runs SpreadCycle (off), the default,
        and answers 1 with ``ParamRejected``."""
        return self.set_param(Param.STEALTHCHOP, 1 if enabled else 0)

    def set_report_rates(self, fast_hz: int = 10, slow_hz: int = 1) -> "StepperNode":
        """Telemetry rates: fast = position/motion, slow = status/env/driver."""
        self.set_param(Param.FAST_RATE_HZ, fast_hz)
        self.set_param(Param.SLOW_RATE_HZ, slow_hz)
        return self

    def set_enable_on_boot(self, enabled: bool = True) -> "StepperNode":
        return self.set_param(Param.ENABLE_ON_BOOT, 1 if enabled else 0)

    def set_zero_on_boot(self, enabled: bool = True) -> "StepperNode":
        return self.set_param(Param.ZERO_ON_BOOT, 1 if enabled else 0)

    def configure_endstop(
        self,
        enabled: bool = True,
        active_high: bool = False,
        action: Union[EndstopAction, int] = EndstopAction.STOP,
    ) -> "StepperNode":
        """Configure the limit input(s) (PB4, and PB5 if fitted).

        ``action``: REPORT (telemetry only), STOP, or STOP_AND_ZERO.
        """
        self.set_param(Param.ENDSTOP_ENABLE, 1 if enabled else 0)
        self.set_param(Param.ENDSTOP_ACTIVE_HIGH, 1 if active_high else 0)
        self.set_param(Param.ENDSTOP_ACTION, int(action))
        return self

    def configure_homing(
        self,
        current_percent: Optional[int] = None,
        backoff_deg: Optional[float] = None,
        timeout_ms: Optional[int] = None,
    ) -> "StepperNode":
        """Homing behavior: reduced current, post-trigger backoff, timeout."""
        if current_percent is not None:
            self.set_param(Param.HOMING_CURRENT, current_percent)
        if backoff_deg is not None:
            self.set_param(Param.HOMING_BACKOFF, backoff_deg)
        if timeout_ms is not None:
            self.set_param(Param.HOMING_TIMEOUT_MS, timeout_ms)
        return self

    # -- blocking telemetry getters -------------------------------------------------------

    def get_status(self, timeout: Optional[float] = None) -> NodeStatus:
        return NodeStatus.decode(self._req(Tel.STATUS, timeout))

    def get_position(self, timeout: Optional[float] = None) -> float:
        """Encoder angle in degrees (multi-turn)."""
        return struct.unpack("<d", self._req(Tel.POSITION, timeout)[:8])[0]

    def get_target(self, timeout: Optional[float] = None) -> float:
        return struct.unpack("<d", self._req(Tel.TARGET, timeout)[:8])[0]

    def get_motion(self, timeout: Optional[float] = None) -> Tuple[float, float]:
        """``(velocity deg/s, position error deg)``."""
        return struct.unpack("<ff", self._req(Tel.MOTION, timeout)[:8])

    def get_velocity(self, timeout: Optional[float] = None) -> float:
        return self.get_motion(timeout)[0]

    def get_encoder_counts(self, timeout: Optional[float] = None) -> int:
        return struct.unpack("<q", self._req(Tel.ENC_COUNTS, timeout)[:8])[0]

    def get_stallguard(self, timeout: Optional[float] = None) -> int:
        """StallGuard result (also available via :meth:`get_driver_status`)."""
        return self.get_driver_status(timeout).stallguard

    def get_driver_status(self, timeout: Optional[float] = None) -> DriverStatus:
        """TMC5160 diagnostics from ``TEL_DRIVER`` (OTPW/OT, shorts, CS, …)."""
        raw = self._req(Tel.DRIVER, timeout)
        status = DriverStatus.decode(raw)
        try:
            self.state.driver = status
            self.state.stallguard = status.stallguard
        except Exception:
            pass
        return status

    def get_env(self, timeout: Optional[float] = None) -> Tuple[float, float]:
        """``(mcu temperature C, bus voltage V)``."""
        return struct.unpack("<ff", self._req(Tel.ENV, timeout)[:8])

    def get_pid_status(self, timeout: Optional[float] = None) -> PidStatus:
        """Closed-loop state: 0 idle, 1 running, 2 settled/holding, 3 fault."""
        return PidStatus.decode(self._req(Tel.PID_STATUS, timeout))

    def get_can_health(self, timeout: Optional[float] = None) -> CanHealth:
        return CanHealth.decode(self._req(Tel.CAN_HEALTH, timeout))

    def get_firmware_version(self, timeout: Optional[float] = None) -> str:
        return self.get_status(timeout).firmware

    # -- internals ---------------------------------------------------------------------

    def _cmd(self, cmd: Cmd, data: bytes = b"") -> None:
        self._bus.send_command(self.node_id, cmd, data)

    def _req(self, tel: Tel, timeout: Optional[float]) -> bytes:
        return self._bus.request(self.node_id, tel, timeout or self.timeout)

    def _guard_motion(self) -> None:
        """Refuse motion on an e-stopped or disabled node.

        Uses cached STATUS; if there is none yet, or it says e-stopped or
        disabled, the status is re-read once (it may be stale right after
        ``enable()``) before raising. Without this, a blocking move on a
        disabled node waits the full timeout for an event that never comes.
        """
        status = self.state.status
        if status is None or status.estopped or not status.enabled or status.stepdir_mode:
            try:
                status = self.ping()
            except RequestTimeout:
                return  # cannot confirm; let the firmware decide
        if status.stepdir_mode:
            raise NotSupported(
                f"node {self.node_id}: SDMODE switch is in the STEP/DIR position; "
                "moves come from CN5 (switch it off for GCSP moves)"
            )
        if status.estopped:
            raise EStopActive(
                f"node {self.node_id} is e-stop latched; call enable() first"
            )
        if not status.enabled:
            raise NotSupported(f"node {self.node_id}: driver disabled; call enable()")

    def _wait_motion_event(self, waiter, timeout: float, what: str) -> None:
        deadline = time.monotonic() + timeout
        while True:
            hit = waiter.wait(max(0.0, deadline - time.monotonic()))
            if hit is None:
                raise RequestTimeout(self.node_id, f"{what} completion", timeout)
            event, detail, data = hit
            if event == Event.ENDSTOP_HIT:
                if detail == 0:
                    continue  # ENDSTOP_ACTION 0 (report only): the move carries on
                raise EndstopHit(self.node_id, int(detail), float(data), what)
            break
        if event == Event.FAULT:
            raise NodeFault(self.node_id, detail)
        if event == Event.ESTOP:
            raise EStopActive(f"node {self.node_id} e-stopped during {what}")

    def __repr__(self) -> str:
        return f"<StepperNode {self.node_id}>"
