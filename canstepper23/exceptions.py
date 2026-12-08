# Adapted from can_stepper/canstepper/exceptions.py (grafito-canstepper 0.2.1, commit 30dcde9).
"""Typed errors raised by the canstepper23 package."""

from __future__ import annotations

from typing import Optional, Tuple


class CANStepperError(Exception):
    """Base class for every canstepper23 error."""


class TransportError(CANStepperError):
    """The underlying serial/CAN transport failed."""


class RequestTimeout(CANStepperError, TimeoutError):
    """A node did not answer a request in time."""

    def __init__(self, node_id: int, what: str, timeout: float):
        self.node_id = node_id
        self.what = what
        self.timeout = timeout
        super().__init__(
            f"node {node_id}: no {what} response within {timeout:.2f}s"
        )


class UnknownParam(CANStepperError):
    """The node does not know the requested parameter ID."""


class ParamRejected(CANStepperError):
    """The node rejected a parameter value (outside its sanity range)."""


class NodeFault(CANStepperError):
    """The node reported a fault (encoder, no-progress, homing timeout)."""

    def __init__(self, node_id: int, fault_code: int, message: str = ""):
        self.node_id = node_id
        self.fault_code = fault_code
        super().__init__(message or f"node {node_id}: fault code {fault_code}")


class HomingFailed(NodeFault):
    """A homing run timed out, faulted, or the method is not supported."""


class EndstopHit(CANStepperError):
    """A limit switch stopped a blocking move (ENDSTOP_ACTION STOP or STOP_AND_ZERO)."""

    def __init__(self, node_id: int, action: int, position_deg: float, what: str = "move"):
        self.node_id = node_id
        self.action = action              # 1 stopped, 2 stopped and position set to 0
        self.position_deg = position_deg  # where the switch triggered (before any zeroing)
        zeroed = ", position set to 0" if action == 2 else ""
        super().__init__(
            f"node {node_id}: limit switch hit at {position_deg:.3f} deg during {what}; "
            f"stopped{zeroed}"
        )


class EStopActive(CANStepperError):
    """Motion was requested while the node is e-stop latched."""


class LimitViolation(CANStepperError):
    """A host-side axis/speed limit would be exceeded."""


class NotHomed(CANStepperError):
    """Motion was requested on an axis that requires homing first."""


class NotSupported(CANStepperError):
    """The operation is not supported by the NEMA 23 board or phase-1 firmware."""


class BoardMismatch(CANStepperError):
    """A node on the bus is not a NEMA 23 board (BOARD_TYPE check failed)."""

    def __init__(self, node_id: int, reported: Optional[int], message: str = ""):
        self.node_id = int(node_id)
        self.reported = reported
        super().__init__(
            message
            or f"node {node_id} reports board type {reported}, expected 23"
        )


class EncoderGateTimeout(CANStepperError, TimeoutError):
    """Both motors did not reach the encoder target within the gate window.

    Used by :class:`~canstepper23.kinematics.IndependentDualAxis` when the next
    pass is blocked until *both* encoders are within tolerance of the
    commanded linear position (not merely when step generators go idle).
    """

    def __init__(
        self,
        message: str,
        *,
        target_mm: float = 0.0,
        positions_mm: Optional[Tuple[float, float]] = None,
        timeout: float = 0.0,
    ):
        self.target_mm = target_mm
        self.positions_mm = positions_mm
        self.timeout = timeout
        super().__init__(message)
