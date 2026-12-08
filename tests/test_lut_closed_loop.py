"""Encoder LUT (P7) and closed loop (P8): library API and simulator, firmware 1.0."""

import pytest

from canstepper23 import CANStepperBus, LutStatus, PidStatus
from canstepper23.exceptions import LimitViolation, NodeFault, NotSupported, ParamRejected
from canstepper23.protocol import PARAMS, RESERVED_PARAM_IDS, LutAction, Param
from canstepper23.sim import SimNetwork


@pytest.fixture
def net():
    return SimNetwork([1])


@pytest.fixture
def bus(net):
    b = CANStepperBus(net)
    yield b
    b.close()


def test_ids_shared_with_nema17():
    assert RESERVED_PARAM_IDS == frozenset({6, 21})
    for p, pid in ((Param.CL_MAX_SPEED, 11), (Param.CL_MAX_ACCEL, 12), (Param.PID_KP, 13),
                   (Param.PID_KI, 14), (Param.PID_KD, 15), (Param.PID_TOLERANCE, 16),
                   (Param.LUT_ENABLE, 29), (Param.CL_MAX_JERK, 30), (Param.PID_KA, 31)):
        assert int(p) == pid
    assert [int(a) for a in LutAction] == [0, 1, 2, 3]
    assert PARAMS[Param.PID_KP].default == 10.0
    assert PARAMS[Param.PID_KA].maxv == 1.0
    assert PARAMS[Param.CL_MAX_SPEED].maxv == 42000.0


def test_lut_status_decode():
    s = LutStatus.decode(bytes([1, 0, 200, 0]) + bytes.fromhex("0000003f"))
    assert (s.valid, s.enabled, s.points, s.peak_inl_deg) == (True, False, 200, 0.5)
    with pytest.raises(ValueError):
        LutStatus.decode(b"\x01")


def test_calibrate_needs_enabled_driver(bus):
    node = bus.node(1)
    with pytest.raises(NotSupported):
        node.calibrate_encoder_lut(timeout=1.0)        # host refuses: driver disabled


def test_calibrate_fails_without_encoder(bus, net):
    node = bus.node(1).enable()
    net.node(1).encoder_ok = False
    with pytest.raises(NodeFault, match="encoder"):
        node.calibrate_encoder_lut(timeout=1.0)
    assert not node.get_lut_status().valid


def test_calibrate_enable_disable_clear(bus):
    node = bus.node(1).enable()
    assert node.get_lut_status() == LutStatus(False, False, 200, 0.0)
    node.calibrate_encoder_lut(timeout=1.0)
    s = node.get_lut_status()
    assert s.valid and s.enabled and s.points == 200
    assert s.peak_inl_deg == pytest.approx(0.6)
    assert node.get_param(Param.LUT_ENABLE) == 1
    node.set_lut_enabled(False)
    assert not node.get_lut_status().enabled
    node.set_lut_enabled(True)
    assert node.get_lut_status().enabled
    node.clear_encoder_lut()
    assert node.get_lut_status() == LutStatus(False, False, 200, 0.0)


def test_lut_survives_load_defaults(bus):
    node = bus.node(1).enable()
    node.calibrate_encoder_lut(timeout=1.0)
    node.load_defaults()
    s = node.get_lut_status()
    assert s.valid and not s.enabled            # table kept, LUT_ENABLE back to 0


def test_closed_loop_needs_lut_and_wiring(bus, net):
    node = bus.node(1).enable()
    node.set_closed_loop(True)                  # accepted (was rejected in phase 1)
    assert node.get_param(Param.CLOSED_LOOP) == 1
    sim = net.node(1)
    assert not sim.closed_loop_available()      # no LUT yet
    node.move_to(90, blocking=True, timeout=1.0)
    assert node.get_pid_status().state == 0     # open loop
    node.calibrate_encoder_lut(timeout=1.0)
    assert sim.closed_loop_available()
    assert node.get_pid_status().state == 2     # holding on the encoder


def test_first_move_learns_wiring(bus, net):
    sim = net.node(1)
    sim.lut_valid = True
    node = bus.node(1).enable()
    node.set_param(Param.LUT_ENABLE, 1).set_closed_loop(True)
    node.move_to(3, blocking=True, timeout=1.0)    # too short to learn
    assert not sim.wiring_learned and node.get_pid_status().state == 0
    node.move_to(10, blocking=True, timeout=1.0)
    assert sim.wiring_learned
    assert node.get_pid_status() == PidStatus(2, PidStatus().fault, 0.0)


def test_closed_loop_lands_on_target_with_reversed_motor(bus, net):
    sim = net.node(1)
    sim.motor_reversed = True                     # open loop would go the wrong way
    node = bus.node(1).enable()
    node.calibrate_encoder_lut(timeout=1.0)
    node.set_closed_loop(True)
    node.move_to(45, blocking=True, timeout=1.0)
    assert node.get_position() == pytest.approx(45.0)
    node.move_by(-90, blocking=True, timeout=1.0)
    assert node.get_position() == pytest.approx(-45.0)
    node.wait_settled(timeout=1.0)


def test_closed_loop_off_ends_hold(bus):
    node = bus.node(1).enable()
    node.calibrate_encoder_lut(timeout=1.0)
    node.set_closed_loop(True).move_to(30, blocking=True, timeout=1.0)
    assert node.get_pid_status().state == 2
    node.set_closed_loop(False)
    assert node.get_pid_status().state == 0
    node.set_closed_loop(True)
    node.disable()
    assert node.get_pid_status().state == 0


def test_velocity_run_is_open_loop(bus, net):
    node = bus.node(1).enable()
    node.calibrate_encoder_lut(timeout=1.0)
    node.set_closed_loop(True).move_to(30, blocking=True, timeout=1.0)
    node.run(100)
    assert node.get_pid_status().state == 0
    node.stop()
    assert node.get_pid_status().state == 2     # holds where it stopped


def test_configure_closed_loop_speed(bus, net):
    node = bus.node(1)
    node.configure_closed_loop_speed(1800, persist=True)
    nvs = net.node(1).nvs
    assert nvs[int(Param.CLOSED_LOOP)] == 1
    assert nvs[int(Param.CL_MAX_SPEED)] == pytest.approx(1800)
    assert nvs[int(Param.CL_MAX_ACCEL)] == pytest.approx(6000)   # 4 x 1800, capped
    assert nvs[int(Param.MAX_SPEED)] == pytest.approx(1800)
    assert nvs[int(Param.PID_KA)] == pytest.approx(0.0)
    with pytest.raises(LimitViolation):
        node.configure_closed_loop_speed(19000)    # over the 18000 deg/s default limit
    with pytest.raises(LimitViolation):
        node.set_cl_max_speed(19000)
    with pytest.raises(ValueError):
        node.configure_closed_loop_speed(0)


def test_set_pid(bus, net):
    node = bus.node(1)
    node.set_pid(12.0, 0.5, 0.4, tolerance_deg=0.2, ka=0.05)
    p = net.node(1).params
    assert p[int(Param.PID_KP)] == pytest.approx(12.0)
    assert p[int(Param.PID_TOLERANCE)] == pytest.approx(0.2)
    with pytest.raises(ParamRejected):
        node.set_param(Param.PID_KA, 2.0)          # 0..1 s
