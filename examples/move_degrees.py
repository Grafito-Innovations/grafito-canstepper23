"""Absolute and relative moves in degrees, with the position read back after each.

    python examples/move_degrees.py [PORT | --sim]

POSITION is the encoder angle. Away from whole turns it can differ from the command by a few
degrees (the encoder magnet's once-per-turn error); returns to 0 deg and whole turns match closely.
"""

from _common import open_bus

with open_bus() as bus:
    bus.discover()
    node = bus.node(1)
    node.set_run_current(30).set_max_speed(720.0).set_acceleration(1440.0)
    node.enable()
    node.set_zero()                              # this shaft position is now 0 deg

    for target in (90.0, 180.0, 360.0, -90.0, 0.0):
        node.move_to(target, blocking=True)      # absolute
        print(f"move_to {target:7.1f}  ->  position {node.get_position():8.2f}")

    for step in (45.0, 45.0, -90.0):
        node.move_by(step, blocking=True)        # relative to the last target
        print(f"move_by {step:7.1f}  ->  position {node.get_position():8.2f}")

    node.disable()
