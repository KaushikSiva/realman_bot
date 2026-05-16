import json
import socket
import time


BODY_IP = "192.168.127.11"
PORT = 8080


sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.connect((BODY_IP, PORT))
sock.settimeout(10)
print("Connected!")

# Try different query commands.
for cmd in [
    {"command": "get_current_arm_state", "device": 2},
    {"command": "get_joint_state", "device": 2},
    {"command": "get_body_state"},
    {"command": "get_waist_state"},
    {"command": "query_state", "device": 2},
    {"command": "get_state", "device": 2},
]:
    msg = json.dumps(cmd) + "\r\n"
    sock.sendall(msg.encode())
    try:
        resp = sock.recv(4096)
        print(f"\nCmd: {cmd['command']} -> {resp.decode().strip()}")
    except Exception:
        print(f"\nCmd: {cmd['command']} -> timeout")
    time.sleep(0.5)

sock.close()
