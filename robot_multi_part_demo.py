import json
import socket
import time


LEFT_ARM_IP = "192.168.127.18"
RIGHT_ARM_IP = "192.168.127.19"
BODY_IP = "192.168.127.11"
PORT = 8080
WAIST_HOME = [0, 0, 0, 0, 0]
HEAD_HOME = [0, 0]


def make_sock(ip, port=PORT):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.connect((ip, port))
    sock.settimeout(10)
    return sock


def send_cmd(sock, cmd):
    msg = json.dumps(cmd) + "\r\n"
    sock.sendall(msg.encode())
    resp = sock.recv(4096)
    return json.loads(resp.decode())


def drain(sock):
    sock.settimeout(0.5)
    try:
        while True:
            data = sock.recv(4096)
            if not data:
                break
            print("  [drained]:", data.decode().strip())
    except socket.timeout:
        pass
    sock.settimeout(10)


def extract_joint_list(payload):
    if isinstance(payload, dict):
        for key in ("joint", "joints"):
            value = payload.get(key)
            if isinstance(value, list):
                return list(value)
        for value in payload.values():
            joints = extract_joint_list(value)
            if joints is not None:
                return joints
    elif isinstance(payload, list):
        for value in payload:
            joints = extract_joint_list(value)
            if joints is not None:
                return joints
    return None


def get_joint_state(sock, device=None):
    cmd = {"command": "get_current_arm_state"}
    if device is not None:
        cmd["device"] = device
    state = send_cmd(sock, cmd)
    if state.get("command") == "error":
        raise ValueError(state.get("msg", "Controller returned an error"))
    joints = extract_joint_list(state)
    if joints is None:
        raise KeyError(
            f"Could not find joint state in controller response: {json.dumps(state)}"
        )
    return joints


def get_joint_state_or_default(sock, default_joints, label, device=None):
    try:
        joints = get_joint_state(sock, device=device)
        print(f"Current {label} joints:", joints)
        return joints
    except (KeyError, ValueError) as exc:
        print(f"Could not query {label} joints; using fallback reset {default_joints}.")
        print("Reason:", exc)
        return list(default_joints)


# RIGHT ARM
print("\n=== RIGHT ARM ===")
sock_r = make_sock(RIGHT_ARM_IP)

right_arm_original = get_joint_state(sock_r)
print("Current joints:", right_arm_original)

print("Moving joint 1 to 20 degrees...")
result = send_cmd(
    sock_r,
    {
        "command": "movej",
        "joint": [20000, 0, 0, 0, 0, 0, 0],
        "v": 20,
        "r": 0,
        "trajectory_connect": 0,
        "block": 1,
    },
)
print("Accepted:", result)
time.sleep(4)
drain(sock_r)

print("Resetting right arm to original position...")
send_cmd(
    sock_r,
    {
        "command": "movej",
        "joint": right_arm_original,
        "v": 20,
        "r": 0,
        "trajectory_connect": 0,
        "block": 1,
    },
)
time.sleep(4)
drain(sock_r)
sock_r.close()
print("Right arm done!")

# WAIST
print("\n=== WAIST ===")
sock_b = make_sock(BODY_IP)
waist_original = get_joint_state_or_default(
    sock_b, WAIST_HOME, "waist", device=2
)

print("Moving waist joint 1 to 5 degrees...")
result = send_cmd(
    sock_b,
    {
        "command": "movej",
        "device": 2,
        "joint": [5000, 0, 0, 0, 0],
        "v": 20,
        "r": 0,
    },
)
print("Accepted:", result)
time.sleep(4)
drain(sock_b)

print("Resetting waist to original position...")
send_cmd(
    sock_b,
    {
        "command": "movej",
        "device": 2,
        "joint": waist_original,
        "v": 20,
        "r": 0,
    },
)
time.sleep(4)
drain(sock_b)
print("Waist done!")

# HEAD
print("\n=== HEAD ===")
head_original = get_joint_state_or_default(sock_b, HEAD_HOME, "head", device=3)
print("Head look left (joint 1 to 10 degrees)...")
result = send_cmd(
    sock_b,
    {
        "command": "movej",
        "device": 3,
        "joint": [10000, 0],
        "v": 20,
        "r": 0,
    },
)
print("Accepted:", result)
time.sleep(3)
drain(sock_b)

print("Resetting head to original position...")
send_cmd(
    sock_b,
    {
        "command": "movej",
        "device": 3,
        "joint": head_original,
        "v": 20,
        "r": 0,
    },
)
time.sleep(3)
drain(sock_b)
sock_b.close()
print("Head done!")

# GRIPPER (LEFT ARM)
print("\n=== GRIPPER (LEFT ARM) ===")
sock_l = make_sock(LEFT_ARM_IP)

print("Gripper OPEN...")
result = send_cmd(sock_l, {"command": "hand_follow_pos", "hand_pos": [1000]})
print("Result:", result)
time.sleep(2)

print("Gripper CLOSE...")
result = send_cmd(sock_l, {"command": "hand_follow_pos", "hand_pos": [0]})
print("Result:", result)
time.sleep(2)

sock_l.close()
print("\nAll done!")
