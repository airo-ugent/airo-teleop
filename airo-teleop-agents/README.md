# IDlab-AIRO teleop agents package

This package provides common bindings between teleop devices (airo-teleop-devices) and manipulators (airo-robots). These are intended to be plug-and-play, e.g. for a teleoperation demo. For example: if you want to control any UR arm and parallel position gripper with a Gello teleoperation arm, you'd instantiate the Gello4UR_ParallelGripper class from `gello_teleop_agents.py`. See also the `examples` folder.

Executing the action that a TeleopAgent returns is done outside of the scope of the TeleopAgent class. This is because the user must be free to use different movement commands (e.g. high frequency servoing vs discrete, low frequency moves), to change the order of the UR and gripper move command, to decide whether to .wait() for a gripper and/or UR command, ... .

The SpaceMouse agents take an `action_mode`: `"absolute"` (default) returns the new TCP pose (and gripper width), `"delta"` returns the step itself as `[dx, dy, dz, drx, dry, drz(, dgripper)]` and needs no robot connection, e.g. for recording delta-action datasets.

Phone teleoperation (iOS/Android) is available via `Phone4PositionManipulator` and, with a gripper, `Phone4PositionManipulator_ParallelGripper`. See `examples/phone4ur_example.py` and `examples/phone4ur_robotiq_example.py`. On iOS, run the HEBI Mobile I/O app on the same network as the PC; on Android, open the web UI URL printed at start. Hold B1 (iOS) or Move (Android) to move; precision mode, which scales the motion down by `precision_scale` (default 0.25), is toggled with B2 on iOS or the precision toggle on Android; the gripper steps closed / open while B3 / B4 (iOS) or the web UI's close / open buttons (Android) are held, whether or not the arm is moving, at `gripper_speed` (set the gripper's own speed to match, see `phone4ur_robotiq_example.py`). `reset()` makes the agent restart from the measured TCP pose and gripper width, e.g. after a policy rollout moved the robot. On iOS the buttons are labelled move / precision / close / open in the app.

Meta Quest VR teleoperation is available via `Vr4PositionManipulator` and `Vr4PositionManipulator_ParallelGripper` (`vr_teleop_agents.py`), on top of `VrTeleopDevice` (setup in the airo-teleop-devices README). One controller drives one arm with a clutch: hold GRIP to move (the TCP follows the controller's motion since the press, in the robot base frame), release it to reposition your hand; holding the TRIGGER as well scales the motion down by `precision_scale` (default 0.25) for precise positioning, without a jump when pressed or released mid-stroke; the gripper keeps the width it has at start and steps open while B is held, closed while A is held (X/Y on the left controller; `gripper_mode="analog"`/`"binary"` use the trigger instead). Recenter the headset while facing the robot base axis given as `operator_forward_axis`. The robot never moves without a fresh, valid pose and a held grip, and steps are clamped (`max_translation_step_m`, `max_rotation_step_rad`); while the grip is released, an arm found more than two step limits away from the held command (moved by something else) is held where it is instead of jumping back. `close()` only closes a VR device the agent created, not one passed in as `vr_device`. See `examples/vr4ur_schunk_example.py` (prints only until `CONTROL_ROBOT = True`).

### Examples per gripper
Examples for a UR arm with a gripper, in `examples/`:

| Device | Schunk | Robotiq 2F-85 |
|---|---|---|
| Gello | `gello4ur_schunk_example.py` | `gello4ur_robotiq_example.py` |
| SpaceMouse | `spacemouse4ur_schunk_example.py` | `spacemouse4ur_robotiq_example.py` |
| Meta Quest (VR) | `vr4ur_schunk_example.py` | `vr4ur_robotiq_example.py` |
| Phone (iOS/Android) | | `phone4ur_robotiq_example.py` |

The Robotiq is driven through the Robotiq URCap on the UR controller (`Robotiq2F85(host_ip=<robot IP>)`), so it needs no USB connection. Each Robotiq `move()` is a blocking round trip to the controller, so the Robotiq examples only send a new width when it changed by more than a small deadband. Set `CONTROL_ROBOT = False` first to only print the actions.
