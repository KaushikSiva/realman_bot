import json
import socket
import sys
import time


BODY_IP = "192.168.127.11"
PORT = 8080
SPEED = 10
WAIT_SECONDS = 5
JOINT_COUNT = 5


def send_cmd(sock, cmd):
    msg = json.dumps(cmd) + "\r\n"
    sock.sendall(msg.encode())
    resp = sock.recv(4096)
    return json.loads(resp.decode())


def main():
    if len(sys.argv) != 3:
        print("Usage: python body_axis_test.py <joint_index_1_to_5> <value>")
        sys.exit(1)

    joint_index = int(sys.argv[1])
    value = int(sys.argv[2])

    if joint_index < 1 or joint_index > JOINT_COUNT:
        print(f"joint_index must be between 1 and {JOINT_COUNT}")
        sys.exit(1)

    target = [0] * JOINT_COUNT
    target[joint_index - 1] = value

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.connect((BODY_IP, PORT))
    sock.settimeout(10)
    print("Connected!")
    print(f"Testing body joint {joint_index} with target: {target}")

    result = send_cmd(
        sock,
        {
            "command": "movej",
            "device": 2,
            "joint": target,
            "v": SPEED,
            "r": 0,
        },
    )
    print("Accepted:", result)

    time.sleep(WAIT_SECONDS)
    sock.close()
    print("Done!")


if __name__ == "__main__":
    main()
