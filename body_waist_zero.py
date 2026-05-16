import json
import socket
import time


BODY_IP = "192.168.127.11"
PORT = 8080
WAIST_TARGET = [0, 0, 0, 0, 0]
SPEED = 10
WAIT_SECONDS = 5


def send_cmd(sock, cmd):
    msg = json.dumps(cmd) + "\r\n"
    sock.sendall(msg.encode())
    resp = sock.recv(4096)
    return json.loads(resp.decode())


sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.connect((BODY_IP, PORT))
sock.settimeout(10)
print("Connected!")

print(f"Lowering waist to kneel target: {WAIST_TARGET}")
result = send_cmd(
    sock,
    {
        "command": "movej",
        "device": 2,
        "joint": WAIST_TARGET,
        "v": SPEED,
        "r": 0,
    },
)
print("Accepted:", result)

time.sleep(WAIT_SECONDS)
print("Done!")
sock.close()
