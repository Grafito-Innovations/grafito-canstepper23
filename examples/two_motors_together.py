# Adapted from the grafito-canstepper (NEMA 17) example of the same name.
"""Two motors on one CAN bus, moved together as a group.

    python examples/two_motors_together.py [PORT | --sim]

Needs two boards with different node IDs (1 and 2) on one CAN bus, with USB-C on either
board. It also runs on the simulator.
"""

import sys

from _common import open_bus

with open_bus() as bus:
    nodes = bus.discover()
    print("nodes on the bus:", nodes)
    if not {1, 2} <= set(nodes):
        sys.exit("Needs nodes 1 and 2 on one CAN bus.")

    group = bus.group([1, 2])
    group.each(lambda n: n.set_run_current(30).set_max_speed(720.0).set_acceleration(1440.0))
    group.enable().set_zero()

    for target in (90.0, 360.0, 0.0):
        # One broadcast frame starts both motors at once; waits for each node's MOVE_DONE.
        # (group.move_to(target) sends one frame per node instead.)
        bus.broadcast_move_to(target, wait_for=group.node_ids, timeout=10.0)
        positions = {nid: round(bus.node(nid).get_position(), 2) for nid in group.node_ids}
        print(f"move_to {target:6.1f}  ->  {positions}")

    group.disable()
