"""Teleoperate a UR arm + Robotiq 2F-85 gripper with a phone.

iOS (HEBI Mobile I/O app, on the same network as this PC): hold B1 ("move") to move the arm, press B2 ("precision")
to toggle slow, precise motion, hold B3 ("close") / B4 ("open") to close / open the gripper.
Android (open the printed URL in Chrome): hold Move to move the arm, the precision toggle for slow motion, and the
close / open buttons for the gripper.

At start, hold the phone flat, screen up, top edge pointing along PHONE_FORWARD_AXIS of the robot base, and press
B1 (iOS) or Move (Android) to calibrate. Don't cover the phone camera: tracking uses it.
Start with CONTROL_ROBOT = False: the targets are only printed, so you can check the directions first.
"""

import time

from airo_robots.grippers.hardware.robotiq_2f85_urcap import Robotiq2F85
from airo_robots.manipulators.hardware.ur_rtde import URrtde
from loguru import logger

from airo_teleop_agents.phone_teleop_agents import Phone4PositionManipulator_ParallelGripper
from airo_teleop_phone import PhoneConfig, PhoneOS

#=============Example configuration==================#
UR_IP = "10.42.0.162"
PHONE_OS = PhoneOS.IOS  # or PhoneOS.ANDROID
PHONE_FORWARD_AXIS = "-x"  # robot base axis the phone's top edge points along at calibration: "+x", "-x", "+y", "-y"
ENABLE_TRANSLATIONS = True
ENABLE_ROTATIONS = True
CONTROL_ROBOT = False  # If True, will command the UR robot & Robotiq; if False, will only print the teleop actions
# Gripper speed while close / open is held (m/s); also set as the Robotiq's own speed: at its default 0.15 m/s it
# reaches each small target early and waits for the next one, which is jerky
GRIPPER_SPEED = 0.05
# Each Robotiq move() is a blocking round trip to the URCap, so only send a new width when it changed this much (m)
GRIPPER_DEADBAND = 0.001
LOOP_DELAY = 0.1  # seconds (10 Hz)
#=================================================#

ur = URrtde(ip_address=UR_IP)
# The Robotiq 2F-85 is driven through the Robotiq URCap on the UR controller, so it uses the robot's IP.
robotiq = Robotiq2F85(host_ip=UR_IP)
robotiq.speed = GRIPPER_SPEED  # clipped to the Robotiq's speed range
teleop_agent = Phone4PositionManipulator_ParallelGripper(
    position_manipulator=ur,
    gripper=robotiq,
    phone_config=PhoneConfig(phone_os=PHONE_OS),
    gripper_speed=GRIPPER_SPEED,
    translation_scale=0.5,
    rotation_scale=1.0,
    phone_forward_axis=PHONE_FORWARD_AXIS,
    enable_settle_time_s=0.25,
    max_translation_step_m=0.03,
    max_rotation_step_rad=0.35,
    enabled_axes=[ENABLE_TRANSLATIONS] * 3 + [ENABLE_ROTATIONS] * 3,
    auto_connect=True,  # connects and waits for the calibration press
)

last_width = robotiq.get_current_width()
try:
    while True:
        ee_pose, gripper_width = teleop_agent.get_action()
        if CONTROL_ROBOT:
            ur.servo_to_tcp_pose(ee_pose, duration=LOOP_DELAY)
            if abs(gripper_width - last_width) > GRIPPER_DEADBAND:
                robotiq.move(width=gripper_width)
                last_width = gripper_width
        logger.info(f"precision={teleop_agent.precision} ee_pose={ee_pose}, gripper={gripper_width * 1000:.0f} mm")
        time.sleep(LOOP_DELAY)
except KeyboardInterrupt:
    pass
finally:
    if CONTROL_ROBOT:
        ur.rtde_control.servoStop()
