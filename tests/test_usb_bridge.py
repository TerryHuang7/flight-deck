"""dev/usb_bridge.py's interlock: which flight packets reach the radio (no hardware needed)."""
import struct
import sys
from pathlib import Path

import pytest

pytest.importorskip('usb')
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'dev'))
from usb_bridge import refusal  # noqa: E402

GENERIC = 0x70  # port 7, channel 0


def hover(z, vx=0.0, vy=0.0, yawrate=0.0):
    return bytes([GENERIC]) + struct.pack('<Bffff', 5, vx, vy, yawrate, z)


@pytest.mark.parametrize('packet', [
    hover(0.0), hover(0.5), hover(1.0), hover(0.5, vx=0.3), hover(0.5, vy=-0.3), hover(0.3, vx=0.2121, vy=0.2121),
    hover(0.7, yawrate=45), hover(0.7, yawrate=-45), bytes([GENERIC, 0]),
])
def test_allowed(packet):
    assert refusal(packet) is None


@pytest.mark.parametrize('packet', [
    hover(1.2), hover(-0.1), hover(0.5, vx=0.4), hover(0.5, vx=0.3, vy=0.3), hover(0.5, yawrate=60), hover(0.1, vx=0.1),
    hover(0.5, vx=float('nan')), hover(0.5, yawrate=float('nan')), hover(float('nan')),
    bytes([GENERIC, 1]) + bytes(16), bytes([GENERIC, 7]) + bytes(16), bytes([0x30]) + bytes(14), bytes([0x80, 7]),
])
def test_refused(packet):
    assert refusal(packet)
