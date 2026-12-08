# Adapted from the grafito-canstepper (NEMA 17) example of the same name.
"""Minimal example: configure one node, move it, spin it, stop.

    python examples/spin_one_motor.py [PORT | --sim]
"""

import time

from _common import open_bus

with open_bus() as bus:
    print("nodes on the bus:", bus.discover())

    node = bus.node(1)
    node.set_run_current(30).set_hold_current(15)
    node.set_max_speed(720.0).set_acceleration(1440.0)
    node.enable()                    # boards always boot disabled

    node.move_to(180.0, blocking=True)
    print("position:", round(node.get_position(), 2))

    node.run(360.0)                  # continuous rotation, 360 deg/s (60 rpm)
    time.sleep(2.0)                  # spin for 2 s
    node.stop()
    time.sleep(0.5)                  # ramp down

    node.move_to(0.0, blocking=True)
    print("done at:", round(node.get_position(), 2))
    node.disable()
