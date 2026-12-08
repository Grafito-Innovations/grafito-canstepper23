"""Set parameters, save them to the board's flash, and read them back.

    python examples/save_settings.py [PORT | --sim]
    python examples/save_settings.py [PORT | --sim] --defaults    # restore factory values instead

Settings take effect at once, in RAM; save_config() keeps them over a power cycle. The motor must
be stopped while saving. To check they survived, power-cycle the board and run with --read.
"""

import sys

from canstepper23 import Param

from _common import open_bus

SETTINGS = {
    Param.RUN_CURRENT: 30,
    Param.HOLD_CURRENT: 15,
    Param.MAX_SPEED: 720.0,
    Param.ACCELERATION: 1440.0,
}

with open_bus() as bus:
    bus.discover()
    node = bus.node(1)

    if "--defaults" in sys.argv:
        node.load_defaults()             # factory values, also saved; the node keeps its ID
        print("factory defaults restored and saved")
    elif "--read" not in sys.argv:
        for param, value in SETTINGS.items():
            node.set_param(param, value)
        node.save_config()
        print("saved")

    for param in SETTINGS:
        print(f"{param.name:14s} = {node.get_param(param)}")
