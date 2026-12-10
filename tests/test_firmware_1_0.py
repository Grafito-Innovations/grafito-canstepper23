"""Firmware 1.0 additions: STEP/DIR mode (F13), fault codes 6-9 (F12), version 1.0 (F2)."""

import struct

import pytest

from canstepper23 import CANStepperBus, NodeFault, NotSupported
from canstepper23.protocol import Cmd, Fault, Frame
from canstepper23.sim import SimNetwork
from canstepper23.telemetry import NodeStatus


def test_simulator_reports_firmware_1_1():
    # 1.1 = the 1.0 feature set + the H12 encoder angle-0 fix; the protocol is unchanged.
    bus = CANStepperBus(SimNetwork([1]))
    assert bus.discover() == {1: "1.1"}


def test_stepdir_reported_and_moves_refused_on_host():
    net = SimNetwork([1])
    bus = CANStepperBus(net)
    net.node(1).stepdir = True
    node = bus.node(1)
    node.enable()                       # the driver may be on: the external controller steps it
    st = node.get_status()
    assert st.enabled and st.stepdir_mode is True
    with pytest.raises(NotSupported, match="STEP/DIR"):
        node.move_to(90.0, blocking=True)
    with pytest.raises(NotSupported, match="STEP/DIR"):
        node.run(90.0)


def test_stepdir_raw_move_gets_fault_event():
    net = SimNetwork([1])
    bus = CANStepperBus(net)
    net.node(1).stepdir = True
    bus.node(1).enable()
    seen = []
    bus.on_event(lambda nid, ev, detail, data: seen.append((nid, int(ev), detail)))
    bus.send_command(1, Cmd.MOVE_ABS, struct.pack("<d", 90.0))
    assert (1, 9, int(Fault.STEP_DIR)) in seen
    assert net.node(1).position_deg == 0.0


def test_stepdir_off_moves_normally():
    net = SimNetwork([1])
    bus = CANStepperBus(net)
    node = bus.node(1).enable()
    assert node.get_status().stepdir_mode is False
    node.move_to(90.0, blocking=True)
    assert node.get_position() == pytest.approx(90.0)


@pytest.mark.parametrize("code,name", [(6, "DRIVER_UV"), (7, "DRIVER_SPI"), (8, "SUPPLY_V"), (9, "STEP_DIR")])
def test_new_fault_codes_decode(code, name):
    st = NodeStatus.decode(bytes([0, 0, code, 1, 0, 1, 1, 0x10]))
    assert st.fault == Fault[name]
    assert st.stepdir_mode is True


def test_status_without_diag_byte_has_no_stepdir():
    assert NodeStatus.decode(bytes([0, 0, 0, 1, 0, 1])).stepdir_mode is None
