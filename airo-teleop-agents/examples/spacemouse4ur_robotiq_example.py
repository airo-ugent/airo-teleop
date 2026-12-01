"""Teleoperate a UR arm + Robotiq 2F-85 gripper with a SpaceMouse.

Push / twist the SpaceMouse cap to move the TCP; hold the left button to close the gripper, the right one to open it.
Start with CONTROL_ROBOT = False: the actions are only printed, so you can check the directions first.
"""

import time

from airo_robots.grippers.hardware.robotiq_2f85_urcap import Robotiq2F85
from airo_robots.manipulators.hardware.ur_rtde import URrtde
from loguru import logger

from airo_teleop_agents.spacemouse_teleop_agents import SpaceMouse4PositionManipulator_ParallelGripper

#=============Example configuration==================#
UR_IP = "10.42.0.162"
ENABLE_TRANSLATIONS = True
ENABLE_ROTATIONS = True
ENABLE_GRIPPER = True
CONTROL_ROBOT = False  # If True, will command the UR robot & Robotiq; if False, will only print the teleop actions
# Each Robotiq move() is a blocking round trip to the URCap, so only send a new width when it changed this much (m)
GRIPPER_DEADBAND = 0.001
LOOP_DELAY = 0.05  # seconds
#=================================================#

ur = URrtde(ip_address=UR_IP)
# The Robotiq 2F-85 is driven through the Robotiq URCap on the UR controller, so it uses the robot's IP.
robotiq = Robotiq2F85(host_ip=UR_IP)
teleop_agent = SpaceMouse4PositionManipulator_ParallelGripper(
    position_manipulator=ur,
    gripper=robotiq,
    enabled_axes=[ENABLE_TRANSLATIONS] * 3 + [ENABLE_ROTATIONS] * 3 + [ENABLE_GRIPPER] * 2,
)

if CONTROL_ROBOT:  # Slowly move to start position
    ee_pose, _ = teleop_agent.get_action()
    print(f"initial action={ee_pose}")
    ur.move_to_tcp_pose(ee_pose, joint_speed=0.1).wait()

last_width = robotiq.get_current_width()
try:
    while True:
        ee_pose, gripper_width = teleop_agent.get_action()
        if CONTROL_ROBOT:
            awaitable = ur.servo_to_tcp_pose(ee_pose, duration=LOOP_DELAY)
            if abs(gripper_width - last_width) > GRIPPER_DEADBAND:
                robotiq.move(width=gripper_width)
                last_width = gripper_width
            awaitable.wait()
        logger.info(f"ee_pose={ee_pose}, gripper={gripper_width * 1000:.0f} mm")
        time.sleep(LOOP_DELAY)
except KeyboardInterrupt:
    pass
finally:
    if CONTROL_ROBOT:
        ur.rtde_control.servoStop()
