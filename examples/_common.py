"""Shared by the examples: open a board, or the simulator.

    python examples/<name>.py              # find the board's USB port automatically
    python examples/<name>.py COM5         # or name the port (/dev/ttyACM0 on Linux)
    python examples/<name>.py --sim        # no hardware: built-in simulator, nodes 1 and 2

The examples use gentle values (run current 30 %, low speeds and accelerations) for a first run.
"""

from __future__ import annotations

import sys

from canstepper23 import CANStepperBus

USB_VID, USB_PID = 0x0483, 0x5740  # NEMA 23 board's USB serial port


def find_port() -> str:
    from serial.tools import list_ports

    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (USB_VID, USB_PID)]
    if len(ports) == 1:
        return ports[0]
    seen = ", ".join(p.device for p in list_ports.comports()) or "none"
    if not ports:
        sys.exit(f"No NEMA 23 board found (USB {USB_VID:04x}:{USB_PID:04x}). Is the supply on? "
                 f"Serial ports seen: {seen}. Name the port: python {sys.argv[0]} COM5")
    sys.exit(f"Several boards found ({', '.join(ports)}); name one: python {sys.argv[0]} {ports[0]}")


def is_sim() -> bool:
    return "--sim" in sys.argv[1:]


def open_bus() -> CANStepperBus:
    """The bus from the command line: ``--sim``, a port name, or the board found by USB ID."""
    if is_sim():
        from canstepper23.sim import SimNetwork

        print("simulator: nodes 1 and 2 (moves complete instantly)")
        return CANStepperBus(SimNetwork([1, 2]))
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    port = args[0] if args else find_port()
    print(f"board on {port}")
    return CANStepperBus.serial(port)
