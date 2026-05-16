import argparse
import json
import math
import socket
import sys
import time
import urllib.request
from pathlib import Path

import cv2
import numpy as np


ARM_IP = "192.168.127.19"
ARM_PORT = 8080
DEFAULT_COLOR_URL = (
    "http://192.168.127.113:9090/snapshot?topic=/chest_depth_cam/color/image_raw"
)
DEFAULT_TOPDOWN_RXYZ = [3.14, 0.0, 0.0]


def parse_args():
    parser = argparse.ArgumentParser(
        description="Pick a pen on a tabletop using image->robot XY affine calibration."
    )
    parser.add_argument(
        "--calibration",
        default="tabletop_affine_calibration.json",
        help="Calibration JSON from tabletop_affine_calibration.py",
    )
    parser.add_argument("--arm-ip", default=ARM_IP)
    parser.add_argument("--arm-port", type=int, default=ARM_PORT)
    parser.add_argument("--color-url", default=DEFAULT_COLOR_URL)
    parser.add_argument("--table-z", type=float, required=True, help="Robot grasp Z in meters.")
    parser.add_argument("--above-offset", type=float, default=0.10)
    parser.add_argument("--grasp-z-offset", type=float, default=0.0)
    parser.add_argument("--rz-offset", type=float, default=0.0)
    parser.add_argument("--angle-sign", type=float, default=1.0)
    parser.add_argument("--speed", type=int, default=20)
    parser.add_argument("--gripper-open", type=int, default=1000)
    parser.add_argument("--gripper-speed", type=int, default=500)
    parser.add_argument("--gripper-force", type=int, default=500)
    parser.add_argument("--hue-tolerance", type=int, default=12)
    parser.add_argument("--sv-tolerance", type=int, default=70)
    parser.add_argument("--execute", action="store_true")
    return parser.parse_args()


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
    finally:
        sock.settimeout(10)


def connect_arm(ip, port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.connect((ip, port))
    sock.settimeout(10)
    return sock


def encode_pose(pose):
    return [
        int(round(pose[0] * 1_000_000)),
        int(round(pose[1] * 1_000_000)),
        int(round(pose[2] * 1_000_000)),
        int(round(pose[3] * 1000)),
        int(round(pose[4] * 1000)),
        int(round(pose[5] * 1000)),
    ]


def decode_pose(pose):
    return [
        pose[0] / 1_000_000.0,
        pose[1] / 1_000_000.0,
        pose[2] / 1_000_000.0,
        pose[3] / 1000.0,
        pose[4] / 1000.0,
        pose[5] / 1000.0,
    ]


def find_field(payload, name):
    if isinstance(payload, dict):
        if name in payload:
            return payload[name]
        for value in payload.values():
            found = find_field(value, name)
            if found is not None:
                return found
    elif isinstance(payload, list):
        for value in payload:
            found = find_field(value, name)
            if found is not None:
                return found
    return None


def get_current_pose(sock):
    state = send_cmd(sock, {"command": "get_current_arm_state"})
    raw_pose = find_field(state, "pose")
    if raw_pose is None:
        raise RuntimeError(f"Could not find pose in response: {state}")
    return decode_pose(raw_pose)


def move_pose(sock, pose, speed, step):
    response = send_cmd(
        sock,
        {
            "command": "movej_p",
            "pose": encode_pose(pose),
            "v": speed,
            "r": 0,
            "trajectory_connect": 0,
        },
    )
    print(f"{step} response:", response)
    if not response.get("receive_state", False):
        raise RuntimeError(f"{step} failed: {response}")
    time.sleep(4)
    drain(sock)


def set_gripper_position(sock, position):
    response = send_cmd(
        sock,
        {"command": "set_gripper_position", "position": position, "block": True},
    )
    print("set_gripper_position response:", response)
    if not response.get("state", False):
        raise RuntimeError(f"set_gripper_position failed: {response}")
    time.sleep(2)
    drain(sock)


def close_gripper(sock, speed, force):
    response = send_cmd(
        sock,
        {
            "command": "set_gripper_pick_on",
            "speed": speed,
            "force": force,
            "block": True,
        },
    )
    print("set_gripper_pick_on response:", response)
    if not response.get("state", False):
        raise RuntimeError(f"set_gripper_pick_on failed: {response}")
    time.sleep(2)
    drain(sock)


def fetch_image(url):
    print(f"[1] Fetching image: {url}")
    with urllib.request.urlopen(url) as response:
        raw = response.read()
    image = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise RuntimeError(f"Failed to decode image from {url}")
    print(f"[1] Fetched image shape: {image.shape}")
    return image


def click_point(image):
    selected = {"point": None}

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN:
            selected["point"] = (x, y)

    cv2.namedWindow("click_pen", cv2.WINDOW_NORMAL)
    cv2.setMouseCallback("click_pen", on_mouse)

    while True:
        display = image.copy()
        if selected["point"] is not None:
            cv2.circle(display, selected["point"], 6, (0, 255, 0), -1)
        cv2.imshow("click_pen", display)
        key = cv2.waitKey(20) & 0xFF
        if key in (10, 13):
            break
        if key == 27:
            cv2.destroyAllWindows()
            raise RuntimeError("Selection cancelled.")
    cv2.destroyAllWindows()
    if selected["point"] is None:
        raise RuntimeError("No point selected.")
    return selected["point"]


def circular_hue_distance(a, b):
    diff = np.abs(a.astype(np.int16) - int(b))
    return np.minimum(diff, 180 - diff)


def keep_component_at_seed(mask, seed_xy):
    num_labels, labels = cv2.connectedComponents(mask)
    if num_labels <= 1:
        return mask
    x, y = seed_xy
    label = labels[y, x]
    if label == 0:
        return np.zeros_like(mask)
    return np.where(labels == label, 255, 0).astype(np.uint8)


def build_seed_mask_color_only(color_bgr, seed_xy, hue_tolerance, sv_tolerance):
    x, y = seed_xy
    hsv = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2HSV)
    seed_h, seed_s, seed_v = hsv[y, x]

    hue_diff = circular_hue_distance(hsv[:, :, 0], seed_h)
    sat_diff = np.abs(hsv[:, :, 1].astype(np.int16) - int(seed_s))
    val_diff = np.abs(hsv[:, :, 2].astype(np.int16) - int(seed_v))
    mask = (
        (hue_diff <= hue_tolerance)
        & (sat_diff <= sv_tolerance)
        & (val_diff <= sv_tolerance)
    )
    mask_u8 = (mask.astype(np.uint8) * 255)
    kernel = np.ones((5, 5), np.uint8)
    mask_u8 = cv2.morphologyEx(mask_u8, cv2.MORPH_OPEN, kernel)
    mask_u8 = cv2.morphologyEx(mask_u8, cv2.MORPH_CLOSE, kernel)
    component = keep_component_at_seed(mask_u8, seed_xy)
    if cv2.countNonZero(component) == 0:
        raise RuntimeError("Could not isolate a pen mask from the clicked seed.")
    return component


def pen_geometry(mask):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        raise RuntimeError("No contour found for pen mask.")
    contour = max(contours, key=cv2.contourArea)
    rect = cv2.minAreaRect(contour)
    (cx, cy), (w, h), angle = rect
    if h > w:
        angle += 90.0
    return contour, (int(round(cx)), int(round(cy))), math.radians(angle)


def load_calibration(path):
    payload = json.loads(Path(path).read_text())
    matrix = np.array(payload["image_to_robot_xy_affine"], dtype=float)
    if matrix.shape != (2, 3):
        raise RuntimeError("Calibration affine matrix must be 2x3.")
    return payload, matrix


def image_to_robot_xy(matrix, image_xy):
    vec = np.array([image_xy[0], image_xy[1], 1.0], dtype=float)
    xy = matrix @ vec
    return [float(xy[0]), float(xy[1])]


def overlay_visualization(color_bgr, contour, center_xy, seed_xy):
    overlay = color_bgr.copy()
    cv2.drawContours(overlay, [contour], -1, (0, 255, 0), 2)
    cv2.circle(overlay, center_xy, 6, (0, 0, 255), -1)
    cv2.circle(overlay, seed_xy, 6, (255, 0, 0), -1)
    return overlay


def main():
    args = parse_args()
    print("[0] Starting tabletop pen pick dry run.")
    color = fetch_image(args.color_url)
    print("[2] Click the pen in the image window, then press Enter.")
    seed_xy = click_point(color)
    print(f"[3] Seed point: {seed_xy}")

    pen_mask = build_seed_mask_color_only(
        color, seed_xy, args.hue_tolerance, args.sv_tolerance
    )
    contour, center_xy, pen_angle = pen_geometry(pen_mask)
    print(f"[4] Pen center: {center_xy}, angle_rad={pen_angle:.4f}")

    calib_meta, matrix = load_calibration(args.calibration)
    robot_xy = image_to_robot_xy(matrix, center_xy)
    print(f"[5] Robot XY from calibration: {robot_xy}")

    rz = DEFAULT_TOPDOWN_RXYZ[2] + args.angle_sign * pen_angle + args.rz_offset
    grasp_pose = [
        robot_xy[0],
        robot_xy[1],
        args.table_z + args.grasp_z_offset,
        DEFAULT_TOPDOWN_RXYZ[0],
        DEFAULT_TOPDOWN_RXYZ[1],
        float(rz),
    ]
    above_pose = grasp_pose.copy()
    above_pose[2] += args.above_offset

    sock = connect_arm(args.arm_ip, args.arm_port)
    try:
        current_pose = get_current_pose(sock)
        debug = overlay_visualization(color, contour, center_xy, seed_xy)
        cv2.imwrite("pen_table_pick_debug.png", debug)
        cv2.imwrite("pen_table_pick_mask.png", pen_mask)
        plan = {
            "seed_xy": seed_xy,
            "center_xy": center_xy,
            "robot_xy_m": robot_xy,
            "current_pose_m_rad": current_pose,
            "grasp_pose_m_rad": grasp_pose,
            "above_pose_m_rad": above_pose,
            "pen_angle_rad": pen_angle,
            "calibration_mean_error_m": calib_meta.get("mean_error_m"),
            "debug_image": "pen_table_pick_debug.png",
            "mask_image": "pen_table_pick_mask.png",
        }
        print(json.dumps(plan, indent=2))
        if not args.execute:
            print("Dry run only. Re-run with --execute to move the arm.")
            return

        set_gripper_position(sock, args.gripper_open)
        move_pose(sock, above_pose, args.speed, "move above target")
        move_pose(sock, grasp_pose, args.speed, "descend to target")
        close_gripper(sock, args.gripper_speed, args.gripper_force)
        move_pose(sock, above_pose, args.speed, "retreat")
        print("Pen tabletop pick completed.")
    finally:
        sock.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)
