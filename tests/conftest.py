# Adapted from can_stepper/tests/conftest.py (grafito-canstepper 0.2.1, commit 30dcde9).
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from canstepper23 import CANStepperBus  # noqa: E402
from canstepper23.sim import SimNetwork  # noqa: E402


@pytest.fixture()
def net():
    return SimNetwork([1, 2, 3])


@pytest.fixture()
def cold_bus(net):
    """Bus straight after power-on: NEMA 23 nodes boot disabled (ENABLE_ON_BOOT=0)."""
    b = CANStepperBus(net)
    yield b
    b.close()


@pytest.fixture()
def bus(cold_bus):
    """Bus with every node enabled, as a script would start."""
    cold_bus.enable_all()
    return cold_bus
