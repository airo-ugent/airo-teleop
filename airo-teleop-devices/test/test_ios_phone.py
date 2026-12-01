"""Tests for the iOS phone's B2 precision toggle and B3 / B4 gripper buttons, with a fake HEBI group (no phone or hebi lookup needed)."""

import numpy as np
import pytest

from airo_teleop_phone.config_phone import PhoneConfig, PhoneOS
from airo_teleop_phone.teleop_phone import IOSPhone


class FakeButtons:
    def __init__(self, values):
        self.values = values

    def has_int(self, ch):
        return ch in self.values

    def get_int(self, ch):
        return self.values[ch]


class FakeAnalog:
    def has_float(self, ch):
        return False


class FakeIO:
    def __init__(self, buttons):
        self.a = FakeAnalog()
        self.b = FakeButtons(buttons)


class FakePose:
    def __init__(self, buttons):
        self.ar_position = np.array([0.1, 0.2, 0.3])
        self.ar_orientation = np.array([1.0, 0.0, 0.0, 0.0])  # w, x, y, z
        self.io = FakeIO(buttons)


class FakeGroup:
    size = 1

    def __init__(self):
        self.buttons = {1: 0, 2: 0, 3: 0, 4: 0}

    def get_next_feedback(self):
        return [FakePose(dict(self.buttons))]


@pytest.fixture
def phone():
    phone = IOSPhone.__new__(IOSPhone)  # skip the hebi / teleop import checks
    phone.config = PhoneConfig(phone_os=PhoneOS.IOS)
    phone._group = FakeGroup()
    phone._precision = False
    phone._prev_b2 = False
    phone._calib_pos = np.zeros(3)
    phone._calib_rot_inv = phone._read_pose()[2].inv()
    return phone


def precision_after(phone, b2):
    phone._group.buttons[2] = b2
    return phone.get_action()["phone.raw_inputs"]["precision"]


def test_precision_starts_off(phone):
    assert precision_after(phone, 0) is False


def test_b2_press_toggles_precision_once_per_press(phone):
    assert precision_after(phone, 1) is True  # press: on
    assert precision_after(phone, 1) is True  # still held: no change
    assert precision_after(phone, 0) is True  # release: stays on
    assert precision_after(phone, 1) is False  # second press: off
    assert precision_after(phone, 0) is False


@pytest.mark.parametrize("b3, b4", [(0, 0), (1, 0), (0, 1), (1, 1)])
def test_b3_b4_are_gripper_close_open(phone, b3, b4):
    phone._group.buttons[3] = b3
    phone._group.buttons[4] = b4
    raw_inputs = phone.get_action()["phone.raw_inputs"]
    assert raw_inputs["gripper_close"] is bool(b3)
    assert raw_inputs["gripper_open"] is bool(b4)
