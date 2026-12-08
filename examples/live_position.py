"""Watch the position while a move runs: periodic telemetry, plus polling.

    python examples/live_position.py [PORT | --sim]

The board sends POSITION and MOTION at FAST_RATE_HZ (set here to 20 Hz) and STATUS, DRIVER and
ENV at SLOW_RATE_HZ. node.state holds the latest values without touching the bus; the get_*
methods ask the board and wait for the answer. The simulator sends no periodic telemetry, so
there the POSITION frames counted are only the replies to get_position().
"""

import time

from canstepper23 import Tel

from _common import open_bus

with open_bus() as bus:
    bus.discover()
    node = bus.node(1)
    frames = []
    bus.subscribe(1, Tel.POSITION, frames.append)   # runs on the receive thread: keep it short

    node.set_report_rates(fast_hz=20, slow_hz=1)
    node.set_run_current(30).set_max_speed(360.0).set_acceleration(720.0)
    node.enable()
    node.set_zero()

    node.move_to(360.0)                  # not blocking: watch it
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        moving = node.get_status().moving
        print(f"position {node.get_position():8.2f} deg   moving={moving}")
        if not moving:
            break
        time.sleep(0.1)

    st = node.state
    print(f"{len(frames)} POSITION frames received; last cached position: {st.position_deg}")
    temp_c, volts = node.get_env()
    print(f"MCU {temp_c:.1f} C, supply {volts:.1f} V")
    node.move_to(0.0, blocking=True)
    node.disable()
