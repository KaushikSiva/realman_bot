import argparse
import json
import math
import socket
import sys
import time
import urllib.request

import cv2
import numpy as np


ARM_IP = "192.168.127.19"
ARM_PORT = 8080
DEFAULT_COLOR_URL = (
    "http://192.168.127.113:9090/snapshot?topic=/chest_depth_cam/color/image_raw"
)
DEFAULT_DEPTH_URL = (
    "http://192.168.127.113:9090/snapshot?topic=/chest_depth_cam/depth/image_raw"
)
DEFAULT_INTRINSICS = {
    "fx": 606.9906005859375,
    "fy": 607.466552734375,
    "ppx": 325.2737121582031,
    "ppy": 247.56326293945312,
    "depth_scale": 0.0010000000474974513,
}
DEFAULT_DEPTH_SHAPE = [480, 848]

# These defaults are carried over from the earlier vertical grasp script.
# They must be replaced with your real calibration if the estimated target point is wrong.
DEFAULT_CAMERA_TO_TOOL_ROTATION = [
    [0.012391991619246201, 0.9775253241173848, -0.21045350853076827],
    [-0.9998988955501277, 0.01358205757415265, 0.0042102719255664445],
    [0.006974039098208998, 0.21038005709014823, 0.9775948007008847],
]
DEFAULT_CAMERA_TO_TOOL_TRANSLATION = [
    -0.06864240753156699,
    0.0435019505437101,
    -0.0005546366642718483,
]
DEFAULT_TOPDOWN_RXYZ = [3.14, 0.0, 0.0]


def parse_args():
    parser = argparse.ArgumentParser(
        description="Click-to-pick pen grasp script using RealMan JSON control."
    )
    parser.add_argument("--arm-ip", default=ARM_IP, help="Arm controller IP.")
    parser.add_argument("--arm-port", type=int, default=ARM_PORT, help="Arm controller port.")
    parser.add_argument("--color-url", default=DEFAULT_COLOR_URL, help="RGB snapshot URL.")
    parser.add_argument("--depth-url", default=DEFAULT_DEPTH_URL, help="Depth snapshot URL.")
    parser.add_argument(
        "--manual-depth-mm",
        type=int,
        help="Use this depth value in millimeters instead of fetching a depth image.",
    )
    parser.add_argument(
        "--manual-depth-shape",
        nargs=2,
        type=int,
        metavar=("HEIGHT", "WIDTH"),
        default=DEFAULT_DEPTH_SHAPE,
        help="Depth image shape used when manual depth is supplied.",
    )
    parser.add_argument(
        "--above-offset",
        type=float,
        default=0.10,
        help="Clearance above the target in meters.",
    )
    parser.add_argument(
        "--grasp-z-offset",
        type=float,
        default=0.0,
        help="Extra z offset applied at the final grasp pose in meters.",
    )
    parser.add_argument(
        "--rz-offset",
        type=float,
        default=0.0,
        help="Additional yaw offset in radians after aligning to the pen angle.",
    )
    parser.add_argument(
        "--angle-sign",
        type=float,
        default=1.0,
        help="Sign applied to the pen angle before adding it to rz.",
    )
    parser.add_argument("--speed", type=int, default=20, help="Move speed percentage.")
    parser.add_argument("--gripper-open", type=int, default=1000, help="Gripper open position.")
    parser.add_argument("--gripper-speed", type=int, default=500, help="Gripper speed.")
    parser.add_argument("--gripper-force", type=int, default=500, help="Gripper close force.")
    parser.add_argument(
        "--depth-window",
        type=int,
        default=4,
        help="Radius in pixels for median depth sampling.",
    )
    parser.add_argument(
        "--depth-tolerance-mm",
        type=int,
        default=25,
        help="Depth tolerance around the clicked seed point in raw depth units.",
    )
    parser.add_argument(
        "--hue-tolerance",
        type=int,
        default=12,
        help="HSV hue tolerance used for the seeded pen mask.",
    )
    parser.add_argument(
        "--sv-tolerance",
        type=int,
        default=70,
        help="HSV saturation/value tolerance used for the seeded pen mask.",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Actually move the robot instead of only printing the plan.",
    )
    return parser.parse_args()


def send_cmd(sock, cmd):
    msg = json.dumps(cmd) + "\r\n"
    sock.sendall(msg.encode())
    resp = sock.recv(4096)
    return json.loads(resp.decode())


def drain(sock):
    sock.settimeout(0.5)
    events = []
    try:
        while True:
            data = sock.recv(4096)
            if not data:
                break
            decoded = data.decode().strip()
            events.append(decoded)
            print("  [drained]:", decoded)
    except socket.timeout:
        pass
    finally:
        sock.settimeout(10)
    return events


def connect_arm(ip, port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.connect((ip, port))
    sock.settimeout(10)
    return sock


def decode_pose(pose):
    return [
        pose[0] / 1_000_000.0,
        pose[1] / 1_000_000.0,
        pose[2] / 1_000_000.0,
        pose[3] / 1000.0,
        pose[4] / 1000.0,
        pose[5] / 1000.0,
    ]


def encode_pose(pose):
    return [
        int(round(pose[0] * 1_000_000)),
        int(round(pose[1] * 1_000_000)),
        int(round(pose[2] * 1_000_000)),
        int(round(pose[3] * 1000)),
        int(round(pose[4] * 1000)),
        int(round(pose[5] * 1000)),
    ]


def get_current_pose(sock):
    state = send_cmd(sock, {"command": "get_current_arm_state"})
    raw_pose = find_field(state, "pose")
    if raw_pose is None:
        raise RuntimeError(f"Could not find pose in response: {state}")
    return decode_pose(raw_pose)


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


def fetch_image(url, flags):
    print(f"[1] Fetching image: {url}")
    try:
        with urllib.request.urlopen(url) as response:
            raw = response.read()
    except Exception as exc:
        raise RuntimeError(f"Failed to fetch image from {url}: {exc}") from exc
    array = np.frombuffer(raw, dtype=np.uint8)
    image = cv2.imdecode(array, flags)
    if image is None:
        raise RuntimeError(f"Failed to decode image from {url}")
    print(f"[1] Fetched image shape: {image.shape}")
    return image


def click_point(image):
    selected = {"point": None}
    canvas = image.copy()

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN:
            selected["point"] = (x, y)

    cv2.namedWindow("click_pen", cv2.WINDOW_NORMAL)
    cv2.setMouseCallback("click_pen", on_mouse)

    while True:
        display = canvas.copy()
        if selected["point"] is not None:
            cv2.circle(display, selected["point"], 6, (0, 255, 0), -1)
        cv2.imshow("click_pen", display)
        key = cv2.waitKey(20) & 0xFF
        if key == 13 or key == 10:
            break
        if key == 27:
            cv2.destroyAllWindows()
            raise RuntimeError("Selection cancelled.")

    cv2.destroyAllWindows()
    if selected["point"] is None:
        raise RuntimeError("No point selected.")
    return selected["point"]


def median_depth(depth, x, y, radius):
    y0 = max(0, y - radius)
    y1 = min(depth.shape[0], y + radius + 1)
    x0 = max(0, x - radius)
    x1 = min(depth.shape[1], x + radius + 1)
    patch = depth[y0:y1, x0:x1]
    valid = patch[patch > 0]
    if valid.size == 0:
        raise RuntimeError("No valid depth near selected point.")
    return int(np.median(valid))


def circular_hue_distance(a, b):
    diff = np.abs(a.astype(np.int16) - int(b))
    return np.minimum(diff, 180 - diff)


def build_seed_mask(color_bgr, depth_image, seed_xy, args):
    x, y = seed_xy
    hsv = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2HSV)
    depth_seed = median_depth(depth_image, x, y, args.depth_window)
    seed_h, seed_s, seed_v = hsv[y, x]

    hue_diff = circular_hue_distance(hsv[:, :, 0], seed_h)
    sat_diff = np.abs(hsv[:, :, 1].astype(np.int16) - int(seed_s))
    val_diff = np.abs(hsv[:, :, 2].astype(np.int16) - int(seed_v))
    depth_diff = np.abs(depth_image.astype(np.int32) - int(depth_seed))

    mask = (
        (hue_diff <= args.hue_tolerance)
        & (sat_diff <= args.sv_tolerance)
        & (val_diff <= args.sv_tolerance)
        & (depth_image > 0)
        & (depth_diff <= args.depth_tolerance_mm)
    )

    mask_u8 = (mask.astype(np.uint8) * 255)
    kernel = np.ones((5, 5), np.uint8)
    mask_u8 = cv2.morphologyEx(mask_u8, cv2.MORPH_OPEN, kernel)
    mask_u8 = cv2.morphologyEx(mask_u8, cv2.MORPH_CLOSE, kernel)

    component = keep_component_at_seed(mask_u8, seed_xy)
    if cv2.countNonZero(component) == 0:
        raise RuntimeError("Could not isolate a pen mask from the clicked seed.")
    return component, depth_seed


def build_seed_mask_color_only(color_bgr, seed_xy, args):
    x, y = seed_xy
    hsv = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2HSV)
    seed_h, seed_s, seed_v = hsv[y, x]

    hue_diff = circular_hue_distance(hsv[:, :, 0], seed_h)
    sat_diff = np.abs(hsv[:, :, 1].astype(np.int16) - int(seed_s))
    val_diff = np.abs(hsv[:, :, 2].astype(np.int16) - int(seed_v))

    mask = (
        (hue_diff <= args.hue_tolerance)
        & (sat_diff <= args.sv_tolerance)
        & (val_diff <= args.sv_tolerance)
    )

    mask_u8 = (mask.astype(np.uint8) * 255)
    kernel = np.ones((5, 5), np.uint8)
    mask_u8 = cv2.morphologyEx(mask_u8, cv2.MORPH_OPEN, kernel)
    mask_u8 = cv2.morphologyEx(mask_u8, cv2.MORPH_CLOSE, kernel)
    component = keep_component_at_seed(mask_u8, seed_xy)
    if cv2.countNonZero(component) == 0:
        raise RuntimeError("Could not isolate a pen mask from the clicked seed.")
    return component


def keep_component_at_seed(mask, seed_xy):
    num_labels, labels = cv2.connectedComponents(mask)
    x, y = seed_xy
    if num_labels <= 1:
        return mask
    label = labels[y, x]
    if label == 0:
        return np.zeros_like(mask)
    return np.where(labels == label, 255, 0).astype(np.uint8)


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


def pixel_to_camera(point_xy, depth_value, intrinsics):
    u, v = point_xy
    z = depth_value * intrinsics["depth_scale"]
    x = (u - intrinsics["ppx"]) / intrinsics["fx"] * z
    y = (v - intrinsics["ppy"]) / intrinsics["fy"] * z
    return np.array([x, y, z], dtype=float)


def map_color_pixel_to_depth_pixel(color_xy, color_shape, depth_shape):
    color_h, color_w = color_shape[:2]
    depth_h, depth_w = depth_shape[:2]
    depth_x = int(round(color_xy[0] * depth_w / color_w))
    depth_y = int(round(color_xy[1] * depth_h / color_h))
    depth_x = min(max(depth_x, 0), depth_w - 1)
    depth_y = min(max(depth_y, 0), depth_h - 1)
    return (depth_x, depth_y)


def euler_xyz_to_matrix(rx, ry, rz):
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)

    rx_mat = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    ry_mat = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rz_mat = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return rz_mat @ ry_mat @ rx_mat


def transform_camera_to_base(camera_point, current_pose):
    tool_from_camera_r = np.array(DEFAULT_CAMERA_TO_TOOL_ROTATION, dtype=float)
    tool_from_camera_t = np.array(DEFAULT_CAMERA_TO_TOOL_TRANSLATION, dtype=float)

    tool_point = tool_from_camera_r @ camera_point + tool_from_camera_t

    base_from_tool_r = euler_xyz_to_matrix(
        current_pose[3], current_pose[4], current_pose[5]
    )
    base_from_tool_t = np.array(current_pose[:3], dtype=float)
    return base_from_tool_r @ tool_point + base_from_tool_t


def overlay_visualization(color_bgr, contour, center_xy, seed_xy):
    overlay = color_bgr.copy()
    cv2.drawContours(overlay, [contour], -1, (0, 255, 0), 2)
    cv2.circle(overlay, center_xy, 6, (0, 0, 255), -1)
    cv2.circle(overlay, seed_xy, 6, (255, 0, 0), -1)
    return overlay


def main():
    args = parse_args()
    print("[0] Starting pen click grasp dry run.")
    color = fetch_image(args.color_url, cv2.IMREAD_COLOR)
    depth = None
    depth_shape = tuple(args.manual_depth_shape)
    if args.manual_depth_mm is None:
        depth = fetch_image(args.depth_url, cv2.IMREAD_UNCHANGED)
        if depth.ndim == 3:
            depth = depth[:, :, 0]
        depth_shape = depth.shape[:2]
    print("[2] Click the pen in the image window, then press Enter.")

    seed_xy = click_point(color)
    print(f"[3] Seed point: {seed_xy}")
    if depth is None:
        pen_mask = build_seed_mask_color_only(color, seed_xy, args)
        seed_depth = args.manual_depth_mm
    else:
        pen_mask, seed_depth = build_seed_mask(color, depth, seed_xy, args)
    contour, center_xy, pen_angle = pen_geometry(pen_mask)
    center_depth = (
        args.manual_depth_mm
        if depth is None
        else median_depth(depth, center_xy[0], center_xy[1], args.depth_window)
    )
    print(f"[4] Pen center: {center_xy}, angle_rad={pen_angle:.4f}")

    depth_xy = map_color_pixel_to_depth_pixel(center_xy, color.shape, depth_shape)
    camera_point = pixel_to_camera(depth_xy, center_depth, DEFAULT_INTRINSICS)
    print(f"[5] Camera point (m): {camera_point.tolist()}")

    sock = connect_arm(args.arm_ip, args.arm_port)
    try:
        current_pose = get_current_pose(sock)
        print(f"[6] Current arm pose: {current_pose}")
        target_xyz = transform_camera_to_base(camera_point, current_pose)
        rz = DEFAULT_TOPDOWN_RXYZ[2] + args.angle_sign * pen_angle + args.rz_offset
        grasp_pose = [
            float(target_xyz[0]),
            float(target_xyz[1]),
            float(target_xyz[2] + args.grasp_z_offset),
            DEFAULT_TOPDOWN_RXYZ[0],
            DEFAULT_TOPDOWN_RXYZ[1],
            float(rz),
        ]
        above_pose = grasp_pose.copy()
        above_pose[2] += args.above_offset

        debug = overlay_visualization(color, contour, center_xy, seed_xy)
        cv2.imwrite("pen_click_grasp_debug.png", debug)
        cv2.imwrite("pen_click_grasp_mask.png", pen_mask)
        print("[7] Wrote pen_click_grasp_debug.png and pen_click_grasp_mask.png")

        plan = {
            "seed_xy": seed_xy,
            "center_xy": center_xy,
            "seed_depth_raw": seed_depth,
            "center_depth_raw": center_depth,
            "depth_xy": depth_xy,
            "depth_shape": list(depth_shape),
            "camera_point_m": camera_point.tolist(),
            "current_pose_m_rad": current_pose,
            "grasp_pose_m_rad": grasp_pose,
            "above_pose_m_rad": above_pose,
            "pen_angle_rad": pen_angle,
            "debug_image": "pen_click_grasp_debug.png",
            "mask_image": "pen_click_grasp_mask.png",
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
        print("Pen grasp sequence completed.")
    finally:
        sock.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)
