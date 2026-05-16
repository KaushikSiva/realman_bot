import json
import socket
import time


ROBOT_IP = "192.168.127.18"
ROBOT_PORT = 8080


def send_cmd(sock, cmd):
    msg = json.dumps(cmd) + "\r\n"
    sock.sendall(msg.encode())
    resp = sock.recv(4096)
    return json.loads(resp.decode())


def drain(sock):
    """Flush any pending messages from the robot."""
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


sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.connect((ROBOT_IP, ROBOT_PORT))
sock.settimeout(10)
print("Connected!")

# Query current state.
state = send_cmd(sock, {"command": "get_current_arm_state"})
print("Current joints:", state["arm_state"]["joint"])

# Move joint 1 to 30 degrees.
print("\nMoving joint 1 to 30 degrees...")
result = send_cmd(
    sock,
    {
        "command": "movej",
        "joint": [30000, 0, 0, 0, 0, 0, 0],
        "v": 20,
        "r": 0,
        "trajectory_connect": 0,
        "block": 1,
    },
)
print("Accepted:", result)

# Wait for motion to complete, then drain events.
time.sleep(4)
drain(sock)

# Query cleanly after movement.
state2 = send_cmd(sock, {"command": "get_current_arm_state"})
print("New joints:", state2["arm_state"]["joint"])

# Move back to zero.
print("\nMoving back to 0 degrees...")
result2 = send_cmd(
    sock,
    {
        "command": "movej",
        "joint": [0, 0, 0, 0, 0, 0, 0],
        "v": 20,
        "r": 0,
        "trajectory_connect": 0,
        "block": 1,
    },
)
print("Accepted:", result2)

time.sleep(4)
drain(sock)

sock.close()
print("Done!")
