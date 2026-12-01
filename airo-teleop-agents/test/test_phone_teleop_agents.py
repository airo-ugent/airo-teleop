"""Tests for the phone agent's precision ("sniper") mode, with a fake phone device and robot (no hardware)."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from airo_teleop_agents import phone_teleop_agents
from airo_teleop_agents.phone_teleop_agents import Phone4PositionManipulator

TCP = np.eye(4)
TCP[:3, 3] = [0.4, 0.1, 0.3]
TCP[:3, :3] = Rotation.from_euler("x", np.pi).as_matrix()


class FakePhoneDevice:
    def __init__(self, phone_config=None, auto_connect=True):
        self.last_raw_inputs = {}


class FakeRobot:
    def __init__(self, pose):
        self.pose = pose.copy()

    def get_tcp_pose(self):
        return self.pose.copy()


@pytest.fixture
def agent(monkeypatch):
    monkeypatch.setattr(phone_teleop_agents, "PhoneTeleopDevice", FakePhoneDevice)
    with pytest.warns(UserWarning):
        return Phone4PositionManipulator(
            FakeRobot(TCP),
            phone_config=None,
            translation_scale=1.0,
            rotation_scale=1.0,
            phone_forward_axis="-x",  # identity-like map up to the x/y sign flip
            enable_settle_time_s=0.0,
            max_translation_step_m=0.0,
            max_rotation_step_rad=0.0,
        )


def step(agent, pos=(0.0, 0.0, 0.0), rotvec=(0.0, 0.0, 0.0), enabled=True, precision=False):
    agent.teleop_device.last_raw_inputs = {"precision": precision}
    return agent.transform_func(np.array([*pos, *rotvec, 1.0 if enabled else 0.0]))


def test_precision_scales_translation_and_rotation(agent):
    step(agent, precision=True)  # enable, with precision on from the start
    pose = step(agent, pos=(0.0, 0.0, 0.04), rotvec=(0.0, 0.0, 0.4), precision=True)
    np.testing.assert_allclose(pose[:3, 3], TCP[:3, 3] + [0.0, 0.0, 0.01])
    expected_rot = Rotation.from_rotvec([0.0, 0.0, 0.1]).as_matrix() @ TCP[:3, :3]
    np.testing.assert_allclose(pose[:3, :3], expected_rot, atol=1e-9)


def test_switching_precision_does_not_move_and_restarts_the_stroke(agent):
    step(agent)
    moved = step(agent, pos=(0.0, 0.0, 0.08), rotvec=(0.0, 0.0, 0.2))
    np.testing.assert_allclose(moved[:3, 3], TCP[:3, 3] + [0.0, 0.0, 0.08])

    # switching on at the same phone pose: no jump
    switched = step(agent, pos=(0.0, 0.0, 0.08), rotvec=(0.0, 0.0, 0.2), precision=True)
    np.testing.assert_allclose(switched, moved, atol=1e-9)

    # further phone motion is scaled from the switch point
    fine = step(agent, pos=(0.0, 0.0, 0.12), rotvec=(0.0, 0.0, 0.6), precision=True)
    np.testing.assert_allclose(fine[:3, 3], moved[:3, 3] + [0.0, 0.0, 0.01])
    expected_rot = Rotation.from_rotvec([0.0, 0.0, 0.1]).as_matrix() @ moved[:3, :3]
    np.testing.assert_allclose(fine[:3, :3], expected_rot, atol=1e-9)

    # switching off again: no jump, full scale from there
    off = step(agent, pos=(0.0, 0.0, 0.12), rotvec=(0.0, 0.0, 0.6))
    np.testing.assert_allclose(off, fine, atol=1e-9)
    coarse = step(agent, pos=(0.0, 0.0, 0.14), rotvec=(0.0, 0.0, 0.6))
    np.testing.assert_allclose(coarse[:3, 3], fine[:3, 3] + [0.0, 0.0, 0.02])


def test_precision_ignored_when_disabled(monkeypatch, agent):
    agent.precision_scale = None
    step(agent, precision=True)
    pose = step(agent, pos=(0.0, 0.0, 0.04), precision=True)
    np.testing.assert_allclose(pose[:3, 3], TCP[:3, 3] + [0.0, 0.0, 0.04])


def test_invalid_precision_scale(monkeypatch):
    monkeypatch.setattr(phone_teleop_agents, "PhoneTeleopDevice", FakePhoneDevice)
    with pytest.raises(ValueError):
        Phone4PositionManipulator(FakeRobot(TCP), phone_config=None, precision_scale=0.0)


# ── Phone4PositionManipulator_ParallelGripper ──────────────────────────────

class FakeGripper:
    """Fingers follow the commanded width, unless blocked by an object at `blocked_at`."""

    class Specs:
        min_width = 0.0
        max_width = 0.085

    gripper_specs = Specs()

    def __init__(self, width=0.04, blocked_at=None):
        self.width = width
        self.blocked_at = blocked_at

    def get_current_width(self):
        return self.width

    def command(self, width):
        self.width = max(width, self.blocked_at) if self.blocked_at is not None else width


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def clock(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(phone_teleop_agents.time, "monotonic", clock)
    return clock


@pytest.fixture
def gripper_agent(monkeypatch, clock):
    monkeypatch.setattr(phone_teleop_agents, "PhoneTeleopDevice", FakePhoneDevice)
    with pytest.warns(UserWarning):
        return phone_teleop_agents.Phone4PositionManipulator_ParallelGripper(
            FakeRobot(TCP), FakeGripper(), phone_config=None, gripper_speed=0.05, gripper_max_lead_m=0.003,
            enable_settle_time_s=0.0,
        )


def gripper_step(agent, clock, dt=0.1, enabled=False, **buttons):
    clock.t += dt
    agent.teleop_device.last_raw_inputs = buttons
    pose, width = agent.transform_func(np.array([0.0] * 6 + [1.0 if enabled else 0.0]))
    agent.gripper.command(width)
    return pose, width


def test_gripper_holds_its_width_without_buttons(gripper_agent, clock):
    pose, width = gripper_step(gripper_agent, clock)
    assert width == pytest.approx(0.04)
    np.testing.assert_allclose(pose, TCP)


def test_gripper_speed_is_per_second_not_per_update(gripper_agent, clock):
    gripper_step(gripper_agent, clock)
    _, width = gripper_step(gripper_agent, clock, dt=0.02, gripper_open=True)
    assert width == pytest.approx(0.041)  # 0.05 m/s for 20 ms
    _, width = gripper_step(gripper_agent, clock, dt=0.04, enabled=True, gripper_close=True)
    assert width == pytest.approx(0.039)  # whether or not the arm is enabled
    _, width = gripper_step(gripper_agent, clock, gripper_open=True, gripper_close=True)  # both: no change
    assert width == pytest.approx(0.039)


def test_gripper_step_capped_by_max_lead_and_pause(gripper_agent, clock):
    gripper_step(gripper_agent, clock)
    _, width = gripper_step(gripper_agent, clock, dt=0.1, gripper_open=True)  # 5 mm step, capped at 3 mm lead
    assert width == pytest.approx(0.043)
    gripper_agent.gripper_max_lead_m = 1.0
    _, width = gripper_step(gripper_agent, clock, dt=5.0, gripper_open=True)  # a 5 s pause counts as 0.2 s
    assert width == pytest.approx(0.053)


def test_gripper_clamped_to_its_range(gripper_agent, clock):
    for _ in range(40):
        _, width = gripper_step(gripper_agent, clock, gripper_open=True)
    assert width == pytest.approx(FakeGripper.Specs.max_width)


def test_gripper_squeezes_a_blocking_object_at_most_max_lead(gripper_agent, clock):
    gripper_agent.gripper.blocked_at = 0.03
    for _ in range(10):
        _, width = gripper_step(gripper_agent, clock, gripper_close=True)
    assert width == pytest.approx(0.03 - 0.003)


def test_gripper_ignores_stale_buttons(gripper_agent, clock):
    """PhoneTeleopDevice empties last_raw_inputs when the phone sent nothing: the gripper must then hold."""
    gripper_step(gripper_agent, clock)  # the first update only starts the clock
    gripper_step(gripper_agent, clock, gripper_open=True)
    _, width = gripper_step(gripper_agent, clock)
    assert width == pytest.approx(0.04 + 0.003)


def test_reset_restarts_from_the_measured_pose_and_width(gripper_agent, clock):
    gripper_step(gripper_agent, clock, enabled=True)
    pose, _ = gripper_step(gripper_agent, clock, enabled=True)
    gripper_agent.transform_func(np.array([0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 1.0]))
    held, _ = gripper_step(gripper_agent, clock, enabled=False)  # move released: the last command is held
    assert held[2, 3] == pytest.approx(TCP[2, 3] + 0.05 * 0.5)  # default translation_scale

    # something else moves the robot and the gripper (e.g. a policy rollout)
    moved = TCP.copy()
    moved[:3, 3] += [0.1, 0.0, 0.0]
    gripper_agent.position_manipulator.pose = moved
    gripper_agent.gripper.width = 0.02
    gripper_agent.reset()
    pose, width = gripper_step(gripper_agent, clock, enabled=False)
    np.testing.assert_allclose(pose, moved)
    assert width == pytest.approx(0.02)


def test_reset_while_move_held_does_not_jump(agent):
    step(agent)
    step(agent, pos=(0.0, 0.0, 0.05))
    agent.position_manipulator.pose = agent.position_manipulator.get_tcp_pose()  # robot where it was
    agent.reset()
    # move still held: the phone did not re-calibrate, its pose is still 5 cm from its zero
    pose = step(agent, pos=(0.0, 0.0, 0.05))
    np.testing.assert_allclose(pose[:3, 3], TCP[:3, 3])
    pose = step(agent, pos=(0.0, 0.0, 0.07))
    np.testing.assert_allclose(pose[:3, 3], TCP[:3, 3] + [0.0, 0.0, 0.02])


@pytest.mark.parametrize("kwargs", [{"gripper_speed": 0.0}, {"gripper_max_lead_m": 0.0}])
def test_gripper_invalid_parameters(monkeypatch, kwargs):
    monkeypatch.setattr(phone_teleop_agents, "PhoneTeleopDevice", FakePhoneDevice)
    with pytest.raises(ValueError):
        phone_teleop_agents.Phone4PositionManipulator_ParallelGripper(
            FakeRobot(TCP), FakeGripper(), phone_config=None, **kwargs
        )
