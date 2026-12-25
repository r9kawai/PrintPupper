import json
import math
import os
from uuid import uuid4

import zmq


class MujocoInterface:
    """Publish PrintPupper joint targets and selected robot state."""

    # Column and row order of state.joint_angles.
    LEG_NAMES = ("FR", "FL", "BR", "BL")
    AXIS_NAMES = ("Hip", "Leg", "Knee")

    def __init__(self):
        endpoint = os.environ.get("PRINTPUPPER_MUJOCO_BIND", "tcp://127.0.0.1:5555")
        self._session_id = uuid4().hex
        self._sequence = 0
        self._pending = None
        self._socket = zmq.Context.instance().socket(zmq.PUB)
        self._socket.setsockopt(zmq.LINGER, 0)
        self._socket.setsockopt(zmq.SNDHWM, 1)
        try:
            self._socket.bind(endpoint)
        except zmq.ZMQError:
            self.close()
            raise

    def set(self, state, command):
        joint_angles = state.joint_angles
        positions = {
            f"{leg}_{axis}": float(joint_angles[axis_index, leg_index])
            for leg_index, leg in enumerate(self.LEG_NAMES)
            for axis_index, axis in enumerate(self.AXIS_NAMES)
        }
        # Convert the leg-link interior angle to a parent-relative knee rotation.
        for leg in self.LEG_NAMES:
            positions[f"{leg}_Knee"] -= math.pi

        vx, vy = command.horizontal_velocity
        self._pending = {
            "version": 1,
            "session_id": self._session_id,
            "positions_rad": positions,
            "mode": state.now_state.name,
            "horizontal_velocity": [float(vx), float(vy)],
            "yaw_rate": float(command.yaw_rate),
            "pitch": float(command.pitch),
            "height": float(state.height),
        }

    def send(self):
        message = self._pending
        if message is None:
            return
        self._pending = None
        self._sequence += 1
        message["sequence"] = self._sequence
        try:
            payload = json.dumps(message, allow_nan=False).encode("utf-8")
        except ValueError:
            # Skip an invalid frame and leave the hardware control path active.
            return
        try:
            self._socket.send(payload, flags=zmq.DONTWAIT)
        except zmq.Again:
            pass

    def close(self):
        self._socket.close()
