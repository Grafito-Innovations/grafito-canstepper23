"""Continuous rotation with run(): a speed ladder up and down, then a reversal.

    python examples/run_speed.py [PORT | --sim]

Speeds are deg/s (360 deg/s = 60 rpm). The host refuses speeds above the node's limit
(18000 deg/s by default) with LimitViolation.
On the simulator, run() is accepted but the position only advances with SimNetwork.tick().
"""

import time

from _common import is_sim, open_bus

STEP_S = 1.5        # seconds per speed

with open_bus() as bus:
    bus.discover()
    node = bus.node(1)
    node.set_run_current(30).set_acceleration(1440.0)
    node.enable()

    for speed in (180.0, 360.0, 720.0, 1080.0, 720.0, 360.0, -360.0):
        node.run(speed)
        time.sleep(0.01 if is_sim() else STEP_S)
        print(f"run {speed:7.1f} deg/s  ->  measured {node.get_velocity():8.1f} deg/s")

    node.stop()                      # ramped stop at the configured acceleration
    time.sleep(0.01 if is_sim() else 1.0)
    print("stopped at", round(node.get_position(), 2), "deg")
    node.disable()
