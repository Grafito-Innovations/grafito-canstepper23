# Adapted from can_stepper/canstepper/__init__.py (grafito-canstepper 0.2.1, commit 30dcde9).
"""grafito-canstepper23 — host library for the Grafito NEMA 23 CANStepper board (GCSP v1).

Same class names and method signatures as ``canstepper`` (NEMA 17); scripts
port by changing the import.

Quick start::

    from canstepper23 import CANStepperBus

    bus = CANStepperBus.serial("/dev/ttyACM0")
    print(bus.discover())

    node = bus.node(1)
    node.set_run_current(35).set_microsteps(256).enable()
    node.move_to(180.0, blocking=True)

    bus.estop_all()   # single broadcast frame stops every node
"""

from .axis import Axis
from .bus import CANStepperBus
from .exceptions import (
    BoardMismatch,
    CANStepperError,
    EncoderGateTimeout,
    EndstopHit,
    EStopActive,
    HomingFailed,
    LimitViolation,
    NodeFault,
    NotHomed,
    NotSupported,
    ParamRejected,
    RequestTimeout,
    TransportError,
    UnknownParam,
)
from .group import NodeGroup
from .kinematics import (
    Cartesian,
    CoreXY,
    IndependentDualAxis,
    MotionGroup,
)
from .node import SpeedLimits, StepperNode
from .protocol import (
    BOARD_TYPE_NEMA23,
    BROADCAST,
    PARAMS,
    PROTOCOL_VERSION,
    RESERVED_PARAM_IDS,
    Cmd,
    EndstopAction,
    Event,
    Fault,
    Frame,
    HomeMethod,
    LutAction,
    Mode,
    Param,
    Tel,
)
from .telemetry import (
    CanHealth,
    DriverStatus,
    LutStatus,
    NodeState,
    NodeStatus,
    PidStatus,
)
from .tmc5160 import (
    NEMA23_RSENSE_OHM,
    TMC5160_VFS_V,
    commanded_rms_amps,
    full_scale_rms_amps,
)
from .transport import PythonCanTransport, SerialBridgeTransport, Transport

__version__ = "0.2.0"

__all__ = [
    "Axis",
    "BOARD_TYPE_NEMA23",
    "BoardMismatch",
    "BROADCAST",
    "CANStepperBus",
    "CANStepperError",
    "CanHealth",
    "Cartesian",
    "Cmd",
    "commanded_rms_amps",
    "CoreXY",
    "DriverStatus",
    "EncoderGateTimeout",
    "EndstopAction",
    "EndstopHit",
    "EStopActive",
    "Event",
    "Fault",
    "Frame",
    "full_scale_rms_amps",
    "HomeMethod",
    "HomingFailed",
    "IndependentDualAxis",
    "LimitViolation",
    "LutAction",
    "LutStatus",
    "Mode",
    "MotionGroup",
    "NEMA23_RSENSE_OHM",
    "NodeFault",
    "NodeGroup",
    "NodeState",
    "NodeStatus",
    "NotHomed",
    "NotSupported",
    "Param",
    "PARAMS",
    "ParamRejected",
    "PidStatus",
    "PROTOCOL_VERSION",
    "PythonCanTransport",
    "RequestTimeout",
    "RESERVED_PARAM_IDS",
    "SerialBridgeTransport",
    "SpeedLimits",
    "StepperNode",
    "Tel",
    "TMC5160_VFS_V",
    "Transport",
    "TransportError",
    "UnknownParam",
]
