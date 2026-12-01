from typing import Tuple
from airo_teleop_devices.teleop_device import TeleopDevice
import copy
import threading
import time
import warnings
from loguru import logger
import pyspacemouse
import numpy as np
import numpy.typing as npt


class SpaceMouseTeleopDevice(TeleopDevice):
    def __init__(self, deadzone: Tuple[float, float]=(0.1, 0.1)):
        """
        Args:
            deadzone: (translation, rotation) deadzone values. If output of spacemouse is below this value, 
            it is set to 0.
        """
        self._latest_state = None  # newest SpaceMouseState from the reader thread
        self._error: str | None = None  # why the reader thread stopped, if it did
        self._lock = threading.Lock()
        self._warned_no_state = False
        self.running = True
        self.deadzone = deadzone

        # separate thread needed for continuous reading of SpaceMouse
        # cf. https://github.com/wuphilipp/gello_software/blob/main/gello/agents/spacemouse_agent.py
        #
        self.thread = threading.Thread(target=self._spacemouse_thread)
        self.thread.daemon = True
        self.thread.start()

    def _spacemouse_thread(self):
        try:
            with warnings.catch_warnings():
                # get_raw_state's frame conversion is written for the LEGACY axes; pyspacemouse 2.x deprecates them
                warnings.simplefilter("ignore", DeprecationWarning)
                device = pyspacemouse.open(axis_convention=pyspacemouse.AxisConvention.LEGACY)
            if device is None:
                raise RuntimeError("no SpaceMouse found")
            print("SpaceMouse connected successfully!")
        except Exception as e:
            self._error = (
                f"Could not open SpaceMouse: {e}. See the SpaceMouse section of the airo-teleop-devices README "
                "(libhidapi, udev rule); replugging it or another USB port also helps."
            )
            logger.error(self._error)
            return

        try:
            while self.running:
                # non-blocking: the newest state, after any pending HID reports. pyspacemouse updates one state object
                # in place, so keep a copy: get_raw_state then never sees a half-updated one
                state = copy.deepcopy(device.read())
                with self._lock:
                    self._latest_state = state
                time.sleep(0.001)
        except Exception as e:
            self._error = f"Error reading SpaceMouse: {e!r}"
            logger.error(self._error)
        finally:
            device.close()

    def get_raw_state(self) -> npt.NDArray[np.float64]:
        """
        :return: [x, y, z, rx, ry, rz, button0, button1]. A positive rx/ry/rz is a positive rotation around the x/y/z-axis (right-hand rule).
        :raises RuntimeError: if the SpaceMouse could not be opened or read (instead of returning zeros forever)
        """
        if self._error is not None:
            raise RuntimeError(self._error)
        with self._lock:
            state = self._latest_state
        if state is None:  # the reader thread is still opening the device
            if not self._warned_no_state:
                logger.warning("No SpaceMouse state yet (still connecting); returning zeros.")
                self._warned_no_state = True
            return np.array([0.0]*8)

        # Conversion from the spacemouse coordinate frame to a different coordinate frame that makes teleop more intuitive
        # for the orientations: e.g. a positive rx is a positive rotation around the x-axis (right-hand rule).
        rx, ry, rz = -state.pitch, state.roll, -state.yaw
        rot = [rx, ry, rz]

        pos = [state.x, state.y, state.z]

        for i in range(3):
            if abs(pos[i]) < self.deadzone[0]:
                pos[i] = 0
            if abs(rot[i]) < self.deadzone[1]:
                rot[i] = 0

        return np.array([*pos, *rot, *state.buttons], dtype=np.float64)

    def close(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join()
