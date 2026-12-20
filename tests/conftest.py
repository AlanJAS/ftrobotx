import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from ftrobotx.controller import TXController, clear_escape  # noqa: E402
from ftrobotx.simulator import SimulatedTX  # noqa: E402


@pytest.fixture
def sim():
    s = SimulatedTX(extensions=1)
    yield s
    s.close()


@pytest.fixture
def tx(sim):
    clear_escape()
    c = TXController(transport=sim.connect())
    c.open(timeout=3)
    yield c
    c.close()
    clear_escape()


def wait_until(pred, timeout=3.0, step=0.01):
    import time
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(step)
    return False
