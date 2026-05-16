import json
import socket


BODY_IP = "192.168.127.11"
PORT = 8080


sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.connect((BODY_IP, PORT))
sock.settimeout(10)
print("Connected!")

# First query what the waist joints currently are.
msg = json.dumps({"command": "get_current_arm_state", "device": 2}) + "\r\n"
sock.sendall(msg.encode())
resp = sock.recv(4096)
print("Current waist state:", resp.decode())

sock.close()
