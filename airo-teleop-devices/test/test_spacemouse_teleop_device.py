"""Tests for SpaceMouseTeleopDevice's reader thread with a fake pyspacemouse 2.x (no SpaceMouse needed)."""

import time
from types import SimpleNamespace

import numpy as np
import pytest

from airo_teleop_devices import spacemouse_teleop_device as module


class FakeDevice:
    def __init__(self):
        self.state = SimpleNamespace(x=0.5, y=-0.5, z=0.05, roll=0.2, pitch=0.3, yaw=-0.4, buttons=[1, 0])
        self.closed = False

    def read(self):
        return self.state

    def close(self):
        self.closed = True


def wait_until(condition, timeout=2.0):
    end = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.005)


@pytest.fixture
def fake_open(monkeypatch):
    device = FakeDevice()
    calls = []

    def open_(**kwargs):
        calls.append(kwargs)
        return device

    monkeypatch.setattr(module.pyspacemouse, "open", open_)
    return device, calls


def test_reads_the_device_with_the_legacy_axes(fake_open):
    device, calls = fake_open
    spacemouse = module.SpaceMouseTeleopDevice(deadzone=(0.1, 0.1))
    try:
        wait_until(lambda: spacemouse._latest_state is not None)
        state = spacemouse.get_raw_state()
        # z below the deadzone; rx, ry, rz = -pitch, roll, -yaw
        np.testing.assert_allclose(state, [0.5, -0.5, 0.0, -0.3, 0.2, 0.4, 1, 0])
        assert calls[0]["axis_convention"] == module.pyspacemouse.AxisConvention.LEGACY
    finally:
        spacemouse.close()
    assert device.closed


def test_keeps_returning_the_newest_state(fake_open):
    device, _ = fake_open
    spacemouse = module.SpaceMouseTeleopDevice(deadzone=(0.0, 0.0))
    try:
        wait_until(lambda: spacemouse._latest_state is not None)
        first = spacemouse.get_raw_state()
        np.testing.assert_allclose(spacemouse.get_raw_state(), first)  # polling again does not empty anything
        device.state = SimpleNamespace(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0, buttons=[0, 1])
        wait_until(lambda: spacemouse.get_raw_state()[7] == 1)
    finally:
        spacemouse.close()


def test_open_failure_raises_instead_of_returning_zeros(monkeypatch):
    def open_(**kwargs):
        raise RuntimeError("HID API is probably not installed")

    monkeypatch.setattr(module.pyspacemouse, "open", open_)
    spacemouse = module.SpaceMouseTeleopDevice()
    spacemouse.thread.join(timeout=2.0)
    with pytest.raises(RuntimeError, match="Could not open SpaceMouse: HID API"):
        spacemouse.get_raw_state()


def test_read_failure_raises(fake_open):
    device, _ = fake_open

    def broken_read():
        raise OSError("device unplugged")

    device.read = broken_read
    spacemouse = module.SpaceMouseTeleopDevice()
    spacemouse.thread.join(timeout=2.0)
    with pytest.raises(RuntimeError, match="device unplugged"):
        spacemouse.get_raw_state()
    assert device.closed
