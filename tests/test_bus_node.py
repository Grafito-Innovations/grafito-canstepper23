# Adapted from can_stepper/tests/test_bus_node.py (grafito-canstepper 0.2.1, commit 30dcde9).
import time

import pytest

from canstepper23 import (
    BoardMismatch,
    EndstopHit,
    EStopActive,
    Event,
    HomingFailed,
    LimitViolation,
    NotSupported,
    Param,
    ParamRejected,
    RequestTimeout,
    UnknownParam,
)
from canstepper23.protocol import Cmd, RESERVED_PARAM_IDS


def test_discover_finds_all_nodes(bus):
    found = bus.discover(timeout=0.1)
    assert sorted(found) == [1, 2, 3]
    assert all(v == "1.1" for v in found.values())


def test_discover_board_mismatch_unknown_hints_verify_board(bus, net):
    net.node(2)._param_supported = lambda pid: pid != int(Param.BOARD_TYPE)
    with pytest.raises(BoardMismatch) as exc:
        bus.discover(timeout=0.05)
    assert exc.value.node_id == 2 and exc.value.reported is None
    assert "verify_board=False" in str(exc.value)
    # the check can be skipped
    assert sorted(bus.discover(timeout=0.05, verify_board=False)) == [1, 2, 3]


def test_discover_board_mismatch_wrong_type(bus, net):
    net.node(3).params[int(Param.BOARD_TYPE)] = 17
    with pytest.raises(BoardMismatch) as exc:
        bus.discover(timeout=0.05)
    assert exc.value.node_id == 3 and exc.value.reported == 17


def test_ping_and_status(bus):
    status = bus.node(1).ping()
    assert status.enabled
    assert not status.estopped
    assert status.firmware == "1.1"
    assert status.protocol_version == 1
    # STATUS byte 7 is always decoded on NEMA 23
    assert status.home_raw_high is True and status.limit_b_raw_high is True
    assert status.endstop_enabled is False


def test_nodes_boot_disabled(cold_bus):
    status = cold_bus.node(1).ping()
    assert not status.enabled   # ENABLE_ON_BOOT defaults to 0 on NEMA 23


def test_board_type(bus):
    assert bus.node(1).get_board_type() == 23
    with pytest.raises(ParamRejected):
        bus.node(1).set_param(Param.BOARD_TYPE, 5)   # read-only


def test_param_set_get_roundtrip(bus):
    node = bus.node(1)
    node.set_param(Param.MAX_SPEED, 1234.5)
    assert node.get_param(Param.MAX_SPEED) == pytest.approx(1234.5)
    node.set_param("run_current", 55)
    assert node.get_param("run_current") == 55


def test_param_rejected(bus):
    node = bus.node(1)
    with pytest.raises(ParamRejected):
        node.set_param(Param.MICROSTEPS, 3)     # not a power of two
    with pytest.raises(ParamRejected):
        node.set_param(Param.RUN_CURRENT, 250)  # > 100 %
    with pytest.raises(ParamRejected):
        node.set_param(Param.CLOSED_LOOP, 2)    # 0 or 1


def test_reserved_param_ids_answer_unknown(bus):
    # Raw GET_PARAM for NEMA 17-only IDs: the board answers UNKNOWN.
    for pid in sorted(RESERVED_PARAM_IDS):
        reply = bus.request_param_frame(1, Cmd.GET_PARAM, bytes([pid]), pid, timeout=0.1)
        assert reply[1] == 1, pid   # ParamStatus.UNKNOWN


def test_stallguard_params(bus):
    node = bus.node(1)
    node.set_stallguard_threshold(-10)
    assert node.get_param(Param.SGT) == -10
    node.set_param(Param.TCOOLTHRS, 120.0)
    assert node.get_param(Param.TCOOLTHRS) == pytest.approx(120.0)


def test_request_timeout_for_missing_node(bus):
    node = bus.node(7)  # does not exist on the sim bus
    with pytest.raises(RequestTimeout):
        node.get_position(timeout=0.05)


def test_blocking_move_and_position(bus):
    node = bus.node(1)
    node.move_to(180.0, blocking=True, timeout=1.0)
    assert node.get_position() == pytest.approx(180.0)
    node.move_by(-45.0, blocking=True, timeout=1.0)
    assert node.get_position() == pytest.approx(135.0)


def test_disabled_move_guard_raises_instead_of_timing_out(cold_bus):
    node = cold_bus.node(1)
    t0 = time.monotonic()
    with pytest.raises(NotSupported):
        node.move_to(10.0, blocking=True, timeout=30.0)
    assert time.monotonic() - t0 < 2.0
    node.enable()
    node.move_to(10.0, blocking=True, timeout=1.0)
    assert node.get_position() == pytest.approx(10.0)


def test_set_logical_position_does_not_require_motion(bus):
    node = bus.node(1)
    node.set_logical_position(37.5)
    assert node.get_position() == pytest.approx(37.5)


def test_broadcast_move_uses_one_target_for_independent_nodes(bus):
    bus.broadcast_move_to(72.0, wait_for=[1, 2, 3], timeout=1.0)
    for node_id in (1, 2, 3):
        assert bus.node(node_id).get_position() == pytest.approx(72.0)


def test_estop_latches_and_enable_clears(bus):
    node = bus.node(2)
    node.estop()
    assert node.state.status.estopped
    with pytest.raises(EStopActive):
        node.move_to(10.0)
    node.enable()
    assert not node.state.status.estopped
    node.move_to(10.0, blocking=True)
    assert node.get_position() == pytest.approx(10.0)


def test_host_side_speed_limits(bus):
    node = bus.node(1)
    node.set_speed_limits(min_speed=1.0, max_speed=100.0)
    with pytest.raises(LimitViolation):
        node.run(150.0)
    with pytest.raises(LimitViolation):
        node.run(0.5)
    node.run(50.0)  # within limits


def test_default_speed_limit_is_3000_rpm(bus):
    from canstepper23.node import DEFAULT_MAX_SPEED_DEG_S

    assert DEFAULT_MAX_SPEED_DEG_S == 18000.0
    node = bus.node(1)
    node.run(18000.0)             # 3000 rpm: allowed (encoder-verified)
    node.run(-18000.0)             # either direction
    with pytest.raises(LimitViolation):
        node.run(18001.0)
    with pytest.raises(LimitViolation):
        node.run(-24000.0)        # 4000 rpm: not verified in closed loop (C1), refused by default
    node.set_speed_limits()       # clears the default
    node.run(30000.0)


def test_default_speed_limit_applies_to_max_speed(bus, net):
    from canstepper23 import Axis

    node = bus.node(1)
    node.set_max_speed(18000.0)                      # 3000 rpm: allowed
    assert node.get_param(Param.MAX_SPEED) == pytest.approx(18000.0)
    # every route that sets MAX_SPEED is capped, and nothing reaches the board
    for set_it in (
        lambda: node.set_max_speed(18001.0),
        lambda: node.set_param(Param.MAX_SPEED, 24000.0),
        lambda: node.set_param("max_speed", 24000.0),
        lambda: node.set_param(9, 24000.0),
        lambda: Axis(node, rotation_distance=360.0).move_to(10.0, speed=24000.0),
        lambda: bus.group([1, 2]).set_param(Param.MAX_SPEED, 24000.0),
    ):
        with pytest.raises(LimitViolation):
            set_it()
        assert net.node(1).params[int(Param.MAX_SPEED)] == pytest.approx(18000.0)
    # other parameters are not affected by the speed policy
    node.set_param(Param.ACCELERATION, 20000.0)
    # set_speed_limits() with no arguments removes the cap
    node.set_speed_limits()
    node.set_max_speed(30000.0)
    assert node.get_param(Param.MAX_SPEED) == pytest.approx(30000.0)


def test_velocity_mode_with_tick(bus, net):
    node = bus.node(1)
    node.run(90.0)
    net.tick(2.0)
    assert node.get_position() == pytest.approx(180.0)
    node.stop()
    net.tick(1.0)
    assert node.get_position() == pytest.approx(180.0)


def test_invert_dir_reverses_velocity(bus, net):
    node = bus.node(1)
    node.set_direction(True)
    node.run(90.0)
    net.tick(2.0)
    assert node.get_position() == pytest.approx(-180.0)


def test_invert_dir_reverses_position_moves(bus, net):
    node = bus.node(1)
    node.set_direction(True)
    node.move_to(90.0, blocking=True)
    assert node.get_position() == pytest.approx(-90.0)  # open loop: encoder ends at -command
    node.set_direction(False)
    node.move_to(0.0, blocking=True)
    assert node.get_position() == pytest.approx(0.0)


def test_reversed_motor_needs_invert_dir(bus, net):
    net.node(1).motor_reversed = True
    node = bus.node(1)
    node.run(90.0)
    net.tick(1.0)
    assert node.get_position() == pytest.approx(-90.0)
    node.stop()
    node.set_direction(True)
    node.move_to(0.0, blocking=True)
    assert node.get_position() == pytest.approx(0.0)


def test_homing_set_zero(bus):
    node = bus.node(3)
    node.move_to(90.0, blocking=True)
    node.home(method="set_zero")
    assert node.get_position() == pytest.approx(0.0)
    assert node.ping().homed


@pytest.mark.parametrize("method", ["endstop", "stallguard"])
def test_homing_seek_methods(bus, method):
    node = bus.node(1)
    node.configure_homing(backoff_deg=3.0)
    node.move_to(45.0, blocking=True)
    node.home(method=method, direction=-1, speed_deg_s=20.0, timeout=5.0)
    # The simulator "finds" home at once; the axis ends HOMING_BACKOFF away from it.
    assert node.get_position() == pytest.approx(3.0)
    assert node.ping().homed


def test_endstop_homing_refused_when_switch_active(net, bus):
    node = bus.node(1)
    net.node(1).endstop_active = True
    t0 = time.monotonic()
    with pytest.raises(HomingFailed) as exc:
        node.home(method="endstop", direction=-1, speed_deg_s=20.0, timeout=60.0)
    assert time.monotonic() - t0 < 2.0
    assert "HOMING_SWITCH_ACTIVE" in str(exc.value)
    assert not node.ping().homed


def _wait_after_events(bus, net, events):
    """Arm a blocking-move waiter, deliver `events` from SimNode 1, then wait."""
    from canstepper23.protocol import MOTION_EVENTS

    node = bus.node(1)
    with bus.arm_events(1, MOTION_EVENTS) as waiter:
        for evt, detail, data in events:
            net.node(1)._event(evt, detail, data)
        node._wait_motion_event(waiter, 0.5, "move")


@pytest.mark.parametrize("action", [1, 2])
def test_blocking_move_fails_when_limit_stops_it(bus, net, action):
    with pytest.raises(EndstopHit) as exc:
        _wait_after_events(bus, net, [(Event.ENDSTOP_HIT, action, 123.5)])
    assert exc.value.action == action
    assert exc.value.position_deg == pytest.approx(123.5)
    assert "limit switch hit" in str(exc.value)


def test_blocking_move_continues_on_report_only_limit(bus, net):
    # ENDSTOP_ACTION 0: the board only reports the hit; the move still completes.
    _wait_after_events(bus, net, [(Event.ENDSTOP_HIT, 0, 10.0), (Event.MOVE_DONE, 0, 90.0)])


def test_event_subscription(bus):
    hits = []
    bus.on_event(lambda nid, evt, detail, data: hits.append((nid, evt)))
    bus.node(1).move_to(42.0, blocking=True)
    assert (1, Event.MOVE_DONE) in hits


def test_save_and_load_defaults(bus, net):
    node = bus.node(1)
    node.set_param(Param.MAX_SPEED, 999.0)
    node.save_config()
    assert net.node(1).nvs[int(Param.MAX_SPEED)] == pytest.approx(999.0)
    node.load_defaults()
    assert node.get_param(Param.MAX_SPEED) == pytest.approx(18000.0)


def test_left_out_features_absent(bus):
    node = bus.node(1)
    for name in ("ota", "follow", "unfollow", "follow_sync",
                 "set_standstill_mode", "set_stall_threshold"):
        assert not hasattr(node, name), name
    assert not hasattr(bus, "ota")


def test_sim_ignores_follow_and_ota(bus):
    # Commands the NEMA 23 firmware doesn't implement: no reply, no state change.
    for cmd in (Cmd.FOLLOW, Cmd.FOLLOW_SYNC, Cmd.OTA_BEGIN, Cmd.OTA_ABORT):
        bus.send_command(1, cmd, bytes(8))
    assert bus.node(1).ping().mode == 0   # still IDLE
    with pytest.raises(RequestTimeout):
        bus.request(1, 40, timeout=0.05, retries=0)   # FOLLOW_STATUS not sent


# -- simulator aligned with the firmware (0.2.0) ---------------------------------------


def test_mode_returns_to_idle_after_move_done(bus):
    from canstepper23.protocol import Mode

    node = bus.node(1)
    node.move_to(90.0, blocking=True)
    st = node.get_status()
    assert st.mode == Mode.IDLE and not st.moving       # as on the firmware
    assert node.get_motion()[1] == 0.0                   # no position error reported when idle


def test_move_by_is_relative_to_target_then_to_position(bus, net):
    node = bus.node(1)
    node.move_to(90.0, blocking=True)
    node.move_by(10.0, blocking=True)                    # still at the last target: 90 + 10
    assert node.get_target() == pytest.approx(100.0)
    assert node.get_position() == pytest.approx(100.0)
    node.run(90.0)
    net.tick(1.0)
    node.stop()                                          # after a run: relative to the position
    node.move_by(10.0, blocking=True)
    assert node.get_position() == pytest.approx(200.0)


def test_sim_encoder_not_ok(bus, net):
    node = bus.node(1)
    assert node.get_status().encoder_ok
    net.node(1).encoder_ok = False                       # board not mounted / no magnet
    assert not node.get_status().encoder_ok
