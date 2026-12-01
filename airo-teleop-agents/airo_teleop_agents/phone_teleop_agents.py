from typing import Callable, Sequence, Tuple
import time
import warnings

import numpy as np

from airo_teleop_agents.teleop_agent import TeleopAgent
from airo_teleop_devices.phone_teleop_device import PhoneTeleopDevice
from airo_robots.grippers.parallel_position_gripper import ParallelPositionGripper
from airo_robots.manipulators.position_manipulator import PositionManipulator
from airo_typing import HomogeneousMatrixType
from airo_teleop_phone.rotation import Rotation


# a pause between gripper updates longer than this counts as this long, so it does not turn into one large step
_MAX_GRIPPER_DT_S = 0.2

class Phone4PositionManipulator(TeleopAgent):
    def __init__(
        self,
        position_manipulator: PositionManipulator,
        phone_config,
        translation_scale: float = 0.5,
        rotation_scale: float = 1.0,
        phone_forward_axis: str = "-x",
        enable_settle_time_s: float = 0.25,
        max_translation_step_m: float = 0.03,
        max_rotation_step_rad: float = 0.35,
        enabled_axes: Sequence[bool] | None = None,
        auto_connect: bool = True,
        precision_scale: float | None = 0.25,
    ) -> None:
        """
        Teleop agent that maps a phone's calibrated pose to a PositionManipulator TCP pose.

        :param position_manipulator: airo_robots PositionManipulator object, like URrtde
        :param phone_config: airo_teleop_phone.PhoneConfig instance
        :param translation_scale: Scale factor for translation deltas in meters
        :param rotation_scale: Scale factor for rotation deltas in radians
        :param phone_forward_axis: Axis of the base frame the phone top points to at init: "+x", "+y", "-x", "-y"
        :param enable_settle_time_s: Seconds to ignore updates after enable to avoid pose jumps
        :param max_translation_step_m: Max translation step per update in meters
        :param max_rotation_step_rad: Max rotation step per update in radians
        :param enabled_axes: Boolean array for enabling xyz and rpy axes
        :param auto_connect: If True, connect and calibrate during initialization
        :param precision_scale: precision ("sniper") mode: while precision is toggled on (B2 in the HEBI app on iOS; the
            web UI's "precision" toggle on Android; the right controller's button 0 on a WebXR VR device), translation and rotation are scaled by this factor too.
            Switching it restarts the stroke from the last command, so the switch itself does not move the robot.
            None disables precision mode.
        """
        if precision_scale is not None and not 0.0 < precision_scale <= 1.0:
            raise ValueError("precision_scale must be in (0, 1], or None to disable precision mode")
        self.position_manipulator = position_manipulator
        self.translation_scale = translation_scale
        self.rotation_scale = rotation_scale
        self.enabled_axes = list(enabled_axes) if enabled_axes is not None else [True] * 6
        self.phone_forward_axis = phone_forward_axis
        self.enable_settle_time_s = enable_settle_time_s
        self.max_translation_step_m = max_translation_step_m
        self.max_rotation_step_rad = max_rotation_step_rad
        self.precision_scale = precision_scale
        self.precision = False

        warnings.warn(
            "Do not cover the phone camera with your fingers during teleop/calibration.",
            UserWarning,
        )

        self._translation_map, self._rotation_map = self._build_axis_maps(phone_forward_axis)

        self._reference_pose: HomogeneousMatrixType | None = None
        self._command_when_disabled: HomogeneousMatrixType | None = None
        self._prev_enabled = False
        self._enable_time_s: float | None = None
        self._last_command_pose: HomogeneousMatrixType | None = None
        # the phone pose (calibrated, see PhoneTeleopDevice) the current stroke is measured from: zero on enable,
        # re-taken when precision mode is switched
        self._phone_reference_pos = np.zeros(3)
        self._phone_reference_rot = Rotation.from_rotvec(np.zeros(3))

        phone_device = PhoneTeleopDevice(phone_config=phone_config, auto_connect=auto_connect)
        super().__init__(teleop_device=phone_device, transform_func=self._build_transform_func())

    def _build_transform_func(self) -> Callable:
        def transform_func(raw_data: np.ndarray) -> HomogeneousMatrixType:
            if raw_data.shape[0] < 7:
                return self.position_manipulator.get_tcp_pose()
            # print(raw_data)
            pos = raw_data[:3]
            rotvec = raw_data[3:6]
            enabled = bool(raw_data[6] > 0.5)

            pos = np.where(self.get_enabled_axes()[:3], pos, 0.0)
            rotvec = np.where(self.get_enabled_axes()[3:6], rotvec, 0.0)

            if enabled:
                current_pose = self.position_manipulator.get_tcp_pose()
                if not self._prev_enabled or self._reference_pose is None:
                    self._reference_pose = current_pose.copy()
                ref_pose = self._reference_pose if self._reference_pose is not None else current_pose

                if not self._prev_enabled:
                    self._enable_time_s = time.monotonic()
                    self._last_command_pose = ref_pose.copy()
                    # the stroke starts at the phone's current pose. That is zero when the phone re-calibrated on this
                    # enable, but not when the agent was reset() while move was held
                    self._phone_reference_pos = pos.copy()
                    self._phone_reference_rot = Rotation.from_rotvec(rotvec)
                    self.precision = self._precision_on()

                precision = self._precision_on()
                if precision != self.precision:
                    # the scale changes: restart the stroke from here, so the switch itself does not move the robot
                    self._reference_pose = self._last_command_pose.copy()
                    ref_pose = self._reference_pose
                    self._phone_reference_pos = pos.copy()
                    self._phone_reference_rot = Rotation.from_rotvec(rotvec)
                    self.precision = precision

                factor = self.precision_scale if (self.precision and self.precision_scale is not None) else 1.0
                stroke_pos = pos - self._phone_reference_pos
                stroke_rotvec = (Rotation.from_rotvec(rotvec) * self._phone_reference_rot.inv()).as_rotvec()
                mapped_translation = (self._translation_map @ stroke_pos) * self.translation_scale * factor
                mapped_rotvec = (self._rotation_map @ stroke_rotvec) * self.rotation_scale * factor

                delta_rot = Rotation.from_rotvec(mapped_rotvec).as_matrix()
                desired = np.eye(4, dtype=float)
                desired[:3, :3] = delta_rot @ ref_pose[:3, :3]
                desired[:3, 3] = ref_pose[:3, 3] + mapped_translation

                if self._enable_time_s is not None:
                    time_since_enable = time.monotonic() - self._enable_time_s
                    if time_since_enable < self.enable_settle_time_s:
                        desired = (
                            self._last_command_pose.copy()
                            if self._last_command_pose is not None
                            else ref_pose.copy()
                        )
                    else:
                        self._enable_time_s = None

                if self._last_command_pose is not None:
                    translation_delta = desired[:3, 3] - self._last_command_pose[:3, 3]
                    delta_norm = float(np.linalg.norm(translation_delta))
                    if self.max_translation_step_m > 0 and delta_norm > self.max_translation_step_m:
                        desired[:3, 3] = self._last_command_pose[:3, 3] + (
                            translation_delta * (self.max_translation_step_m / delta_norm)
                        )

                    rotation_delta = desired[:3, :3] @ self._last_command_pose[:3, :3].T
                    rotation_delta_rotvec = Rotation.from_matrix(rotation_delta).as_rotvec()
                    rotation_delta_angle = float(np.linalg.norm(rotation_delta_rotvec))
                    if self.max_rotation_step_rad > 0 and rotation_delta_angle > self.max_rotation_step_rad:
                        rotation_delta_rotvec = rotation_delta_rotvec * (
                            self.max_rotation_step_rad / rotation_delta_angle
                        )
                        rotation_delta_clamped = Rotation.from_rotvec(rotation_delta_rotvec).as_matrix()
                        desired[:3, :3] = rotation_delta_clamped @ self._last_command_pose[:3, :3]

                self._last_command_pose = desired.copy()
                self._command_when_disabled = desired.copy()
            else:
                if self._command_when_disabled is None:
                    self._command_when_disabled = self.position_manipulator.get_tcp_pose().copy()
                desired = self._command_when_disabled.copy()
                self._last_command_pose = desired.copy()
                self._enable_time_s = None

            self._prev_enabled = enabled
            return desired

        return transform_func

    @staticmethod
    def _build_axis_maps(phone_forward_axis: str) -> tuple[np.ndarray, np.ndarray]:
        axis_to_yaw = {
            "-x": 0.0,
            "+x": np.pi,
            "+y": -np.pi / 2.0,
            "-y": np.pi / 2.0,
        }
        if phone_forward_axis not in axis_to_yaw:
            raise ValueError(
                "phone_forward_axis must be one of '+x', '+y', '-x', '-y'."
            )

        yaw = axis_to_yaw[phone_forward_axis]
        cos_yaw = float(np.cos(yaw))
        sin_yaw = float(np.sin(yaw))
        yaw_rot = np.array(
            [
                [cos_yaw, -sin_yaw, 0.0],
                [sin_yaw, cos_yaw, 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=float,
        )

        # Base mapping when phone top points toward -x in the base frame.
        translation_map_base = np.array(
            [
                [-1.0, 0.0, 0.0],
                [0.0, -1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=float,
        )
        rotation_map_base = np.array(
            [
                [-1.0, 0.0, 0.0],
                [0.0, -1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=float,
        )

        translation_map = yaw_rot @ translation_map_base
        rotation_map = yaw_rot @ rotation_map_base
        return translation_map, rotation_map

    def reset(self) -> None:
        """Forget the held target: the next action starts from the measured TCP pose.

        While move is released, the agent keeps returning the last pose it commanded. Call this when something else
        moved the robot in the meantime (e.g. a policy rollout or a scripted move), or the robot would move back.
        """
        self._reference_pose = None
        self._command_when_disabled = None
        self._last_command_pose = None
        self._enable_time_s = None
        self._prev_enabled = False
        self._phone_reference_pos = np.zeros(3)
        self._phone_reference_rot = Rotation.from_rotvec(np.zeros(3))

    def _precision_on(self) -> bool:
        """Precision mode: toggled on (B2 on iOS, the web UI's toggle on Android); always False if precision_scale is None."""
        if self.precision_scale is None:
            return False
        raw_inputs = getattr(self.teleop_device, "last_raw_inputs", None) or {}
        return bool(raw_inputs.get("precision", False))

    def get_enabled_axes(self) -> list[bool]:
        return self.enabled_axes


class Phone4PositionManipulator_ParallelGripper(Phone4PositionManipulator):
    def __init__(
        self,
        position_manipulator: PositionManipulator,
        gripper: ParallelPositionGripper,
        phone_config,
        gripper_speed: float = 0.05,
        gripper_max_lead_m: float = 0.006,
        **kwargs,
    ) -> None:
        """
        As Phone4PositionManipulator, plus a parallel gripper. Returns a (4x4 TCP pose, gripper width in metres) tuple.

        The gripper starts at the width it has and changes only while a button is held: close is B3 in the HEBI app
        (iOS) or the web UI's "close" button (Android), open is B4 / "open". This works whether or not the arm is
        enabled. The target moves at `gripper_speed` (independent of the loop rate) but never more than
        `gripper_max_lead_m` beyond the measured width, so fingers blocked by an object squeeze at most that much,
        and stop that close after the button is released.

        Set the gripper's own speed to about `gripper_speed` too (e.g. `gripper.speed = 0.05`): a gripper that runs
        faster (the Robotiq 2F-85 starts at 0.15 m/s) reaches each small target early and waits for the next one,
        which is jerky.

        :param gripper: airo_robots ParallelPositionGripper object, like Robotiq2F85 or SchunkEGK40
        :param gripper_speed: speed of the target width while a button is held, in m/s
        :param gripper_max_lead_m: how far the target may run ahead of the measured width
        :param kwargs: passed on to Phone4PositionManipulator
        """
        if gripper_speed <= 0:
            raise ValueError("gripper_speed must be positive")
        if gripper_max_lead_m <= 0:
            # with a lead <= 0 the target can never move past the fingers: the buttons would silently do nothing
            raise ValueError("gripper_max_lead_m must be positive")
        self.gripper = gripper
        self.gripper_speed = gripper_speed
        self.gripper_max_lead_m = gripper_max_lead_m
        self._gripper_target: float | None = None
        self._gripper_time_s: float | None = None
        super().__init__(position_manipulator, phone_config, **kwargs)

    def reset(self) -> None:
        """As Phone4PositionManipulator.reset; the gripper target also restarts from the measured width."""
        super().reset()
        self._gripper_target = None
        self._gripper_time_s = None

    def gripper_width(self) -> float:
        """Hold the target; move it while close or open is held, at most gripper_max_lead_m past the fingers."""
        now = time.monotonic()
        if self._gripper_target is None:
            self._gripper_target = float(self.gripper.get_current_width())
            self._gripper_time_s = now
        # clip dt, so a pause between updates does not turn into one large step
        dt = min(now - self._gripper_time_s, _MAX_GRIPPER_DT_S)
        self._gripper_time_s = now
        # empty when the phone sent no fresh data (see PhoneTeleopDevice), so stale buttons never move the gripper
        raw_inputs = getattr(self.teleop_device, "last_raw_inputs", None) or {}
        closing = bool(raw_inputs.get("gripper_close", False))
        opening = bool(raw_inputs.get("gripper_open", False))
        if opening != closing:
            specs = self.gripper.gripper_specs
            measured = float(self.gripper.get_current_width())
            step = self.gripper_speed * dt
            if opening:
                target = min(max(self._gripper_target, measured) + step, measured + self.gripper_max_lead_m)
            else:
                target = max(min(self._gripper_target, measured) - step, measured - self.gripper_max_lead_m)
            self._gripper_target = float(np.clip(target, specs.min_width, specs.max_width))
        return self._gripper_target

    def _build_transform_func(self) -> Callable:
        pose_func = super()._build_transform_func()

        def transform_func(raw_data: np.ndarray) -> Tuple[HomogeneousMatrixType, float]:
            return pose_func(raw_data), self.gripper_width()

        return transform_func
