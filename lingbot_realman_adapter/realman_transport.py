import json
import socket
import time
from typing import Any


class RealmanJsonArm:
    def __init__(self, ip: str, port: int):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.connect((ip, port))
        self.sock.settimeout(10)
        self.last_gripper_position = 1000

    def close(self):
        self.sock.close()

    def send_cmd(self, cmd: dict[str, Any]):
        msg = json.dumps(cmd) + "\r\n"
        self.sock.sendall(msg.encode())
        resp = self.sock.recv(4096)
        return json.loads(resp.decode())

    def drain(self):
        self.sock.settimeout(0.5)
        try:
            while True:
                data = self.sock.recv(4096)
                if not data:
                    break
        except socket.timeout:
            pass
        finally:
            self.sock.settimeout(10)

    @staticmethod
    def _find_field(payload: Any, name: str):
        if isinstance(payload, dict):
            if name in payload:
                return payload[name]
            for value in payload.values():
                found = RealmanJsonArm._find_field(value, name)
                if found is not None:
                    return found
        elif isinstance(payload, list):
            for value in payload:
                found = RealmanJsonArm._find_field(value, name)
                if found is not None:
                    return found
        return None

    def get_joint_state_degrees(self):
        state = self.send_cmd({"command": "get_current_arm_state"})
        raw_joint = self._find_field(state, "joint")
        if raw_joint is None:
            raise RuntimeError(f"Could not find joint state in response: {state}")
        return [value / 1000.0 for value in raw_joint[:7]]

    def get_state_vector_compat(self):
        joints = self.get_joint_state_degrees()
        left_arm = joints + [float(self.last_gripper_position)]
        right_arm = [0.0] * 8
        return left_arm + right_arm

    def movej(self, joint_degrees: list[float], speed: int):
        payload = {
            "command": "movej",
            "joint": [int(round(v * 1000.0)) for v in joint_degrees],
            "v": speed,
            "r": 0,
            "trajectory_connect": 0,
            "block": 1,
        }
        response = self.send_cmd(payload)
        if not response.get("receive_state", False):
            raise RuntimeError(f"movej failed: {response}")
        time.sleep(3)
        self.drain()

    def set_gripper_position(self, position: int):
        response = self.send_cmd(
            {"command": "set_gripper_position", "position": position, "block": True}
        )
        if not response.get("state", False):
            raise RuntimeError(f"set_gripper_position failed: {response}")
        self.last_gripper_position = position
        time.sleep(2)
        self.drain()
