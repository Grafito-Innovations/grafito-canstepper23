"""E-stop: stop every node at once, see the latch, and clear it.

    python examples/estop.py [PORT | --sim]

bus.estop_all() is one broadcast frame: every node stops instantly and turns its driver off
(the shaft is then free). The e-stop stays latched, and moves are refused, until enable().
"""

import time

from canstepper23 import EStopActive

from _common import is_sim, open_bus

with open_bus() as bus:
    bus.discover()
    node = bus.node(1)
    node.set_run_current(30).set_acceleration(1440.0)
    node.enable()

    node.run(240.0)
    time.sleep(0.01 if is_sim() else 1.0)
    bus.estop_all()
    status = node.get_status()
    print(f"after estop_all: estopped={status.estopped} enabled={status.enabled}")

    try:
        node.move_to(90.0)
    except EStopActive as exc:
        print("move refused while latched:", exc)

    node.enable()                    # clears the latch
    status = node.get_status()
    print(f"after enable():  estopped={status.estopped} enabled={status.enabled}")
    node.move_to(0.0, blocking=True)
    node.disable()
