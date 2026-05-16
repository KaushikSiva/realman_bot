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

try:
    from ultralytics import YOLO
except ImportError:  # pragma: no cover - optional dependency
    YOLO = None


ARM_IP = "192.168.127.19"
ARM_PORT = 8080
DEFAULT_COLOR_URL = (
    "http://192.168.127.113:9090/snapshot?topic=/chest_depth_cam/color/image_raw"
)
DEFAULT_TOPDOWN_RXYZ = [3.14, 0.0, 0.0]
COCO_BOTTLE_CLASS_ID = 39


def parse_args():
    parser = argparse.ArgumentParser(
        description="Automatically detect a pen-like contour and move the arm near it."
    )
    parser.add_argument(
        "--calibration",
        default="tabletop_affine_calibration.json",
        help="Calibration JSON from tabletop_affine_calibration.py",
    )
    parser.add_argument("--arm-ip", default=ARM_IP)
    parser.add_argument("--arm-port", type=int, default=ARM_PORT)
    parser.add_argument("--color-url", default=DEFAULT_COLOR_URL)
    parser.add_argument(
        "--approach-z",
        type=float,
        required=True,
        help="Absolute robot Z in meters for the safe approach pose.",
    )
    parser.add_argument(
        "--grasp-z",
        type=float,
        help="Absolute robot Z in meters for the final grasp pose. If omitted, the script only approaches.",
    )
    parser.add_argument(
        "--xy-offset",
        nargs=2,
        type=float,
        metavar=("DX", "DY"),
        default=[0.0, 0.0],
        help="Optional XY offset in meters applied after calibration.",
    )
    parser.add_argument("--rz-offset", type=float, default=0.0)
    parser.add_argument("--angle-sign", type=float, default=1.0)
    parser.add_argument("--speed", type=int, default=20)
    parser.add_argument("--gripper-open", type=int, default=1000)
    parser.add_argument("--gripper-speed", type=int, default=500)
    parser.add_argument("--gripper-force", type=int, default=500)
    parser.add_argument("--min-area", type=float, default=150.0)
    parser.add_argument("--max-area", type=float, default=50000.0)
    parser.add_argument("--min-aspect-ratio", type=float, default=3.0)
    parser.add_argument(
        "--yolo-model",
        default="yolov8n.pt",
        help="Ultralytics YOLO model to use for bottle detection.",
    )
    parser.add_argument(
        "--yolo-confidence",
        type=float,
        default=0.25,
        help="Minimum YOLO confidence for bottle detections.",
    )
    parser.add_argument(
        "--target",
        choices=["pen", "bottle"],
        default="pen",
        help="Object type to score for.",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Actually move the robot to the approach pose.",
    )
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


def detect_candidates(color_bgr, target, min_area, max_area, min_aspect_ratio):
    gray = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    edges = cv2.Canny(blur, 50, 150)

    kernel = np.ones((5, 5), np.uint8)
    edges = cv2.dilate(edges, kernel, iterations=1)
    edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area or area > max_area:
            continue

        rect = cv2.minAreaRect(contour)
        (cx, cy), (w, h), angle = rect
        long_side = max(w, h)
        short_side = max(min(w, h), 1.0)
        aspect_ratio = long_side / short_side

        if h > w:
            angle += 90.0

        extent = area / max(w * h, 1.0)
        if target == "pen":
            if aspect_ratio < min_aspect_ratio:
                continue
            score = (aspect_ratio * 2.0) + extent + (area / 1000.0)
        else:
            if aspect_ratio > 6.0:
                continue
            upright_bonus = 1.0 - min(abs(math.degrees(math.radians(angle)) - 90.0), 90.0) / 90.0
            compactness = extent * 2.0
            area_score = area / 500.0
            ratio_score = max(0.0, 4.0 - abs(aspect_ratio - 2.0))
            score = area_score + compactness + ratio_score + upright_bonus
        candidates.append(
            {
                "contour": contour,
                "center_xy": (int(round(cx)), int(round(cy))),
                "angle_rad": math.radians(angle),
                "area": float(area),
                "aspect_ratio": float(aspect_ratio),
                "extent": float(extent),
                "score": float(score),
                "rect": rect,
            }
        )
    return sorted(candidates, key=lambda item: item["score"], reverse=True), edges


def detect_bottle_candidates_yolo(color_bgr, model_name, confidence):
    if YOLO is None:
        raise RuntimeError(
            "ultralytics is not installed. Install it with: pip install ultralytics"
        )

    model = YOLO(model_name)
    results = model.predict(color_bgr, conf=confidence, verbose=False)
    if not results:
        return [], np.zeros(color_bgr.shape[:2], dtype=np.uint8)

    result = results[0]
    boxes = result.boxes
    candidates = []
    debug_mask = np.zeros(color_bgr.shape[:2], dtype=np.uint8)
    if boxes is None:
        return candidates, debug_mask

    for box in boxes:
        cls_id = int(box.cls[0].item())
        if cls_id != COCO_BOTTLE_CLASS_ID:
            continue

        conf = float(box.conf[0].item())
        x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
        w = max(x2 - x1, 1.0)
        h = max(y2 - y1, 1.0)
        area = w * h
        center_xy = (int(round((x1 + x2) / 2.0)), int(round((y1 + y2) / 2.0)))
        aspect_ratio = max(w, h) / max(min(w, h), 1.0)
        rect = ((center_xy[0], center_xy[1]), (w, h), 90.0 if h >= w else 0.0)

        candidates.append(
            {
                "contour": None,
                "center_xy": center_xy,
                "angle_rad": 0.0,
                "area": float(area),
                "aspect_ratio": float(aspect_ratio),
                "extent": 1.0,
                "score": conf,
                "rect": rect,
                "bbox_xyxy": [x1, y1, x2, y2],
                "confidence": conf,
                "detector": "yolo",
            }
        )
        cv2.rectangle(
            debug_mask,
            (int(round(x1)), int(round(y1))),
            (int(round(x2)), int(round(y2))),
            255,
            2,
        )

    return sorted(candidates, key=lambda item: item["score"], reverse=True), debug_mask


def overlay_visualization(color_bgr, candidates):
    overlay = color_bgr.copy()
    for index, candidate in enumerate(candidates):
        color = (0, 255, 0) if index == 0 else (0, 255, 255)
        if candidate.get("detector") == "yolo" and "bbox_xyxy" in candidate:
            x1, y1, x2, y2 = [int(round(v)) for v in candidate["bbox_xyxy"]]
            cv2.rectangle(overlay, (x1, y1), (x2, y2), color, 2)
        else:
            box = cv2.boxPoints(candidate["rect"]).astype(np.int32)
            cv2.drawContours(overlay, [box], 0, color, 2)
        cv2.circle(overlay, candidate["center_xy"], 5, (0, 0, 255), -1)
        label = f"{index + 1}:{candidate['score']:.2f}"
        label_xy = (candidate["center_xy"][0] + 8, candidate["center_xy"][1] - 8)
        cv2.putText(
            overlay,
            label,
            label_xy,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            color,
            1,
            cv2.LINE_AA,
        )
    return overlay


def main():
    args = parse_args()
    print("[0] Starting automatic pen approach dry run.")
    color = fetch_image(args.color_url)
    calib_meta, matrix = load_calibration(args.calibration)
    if args.target == "bottle":
        candidates, edges = detect_bottle_candidates_yolo(
            color, args.yolo_model, args.yolo_confidence
        )
    else:
        candidates, edges = detect_candidates(
            color, args.target, args.min_area, args.max_area, args.min_aspect_ratio
        )
    if not candidates:
        raise RuntimeError(f"No {args.target}-like contour detected.")

    best = candidates[0]
    robot_xy = image_to_robot_xy(matrix, best["center_xy"])
    robot_xy[0] += args.xy_offset[0]
    robot_xy[1] += args.xy_offset[1]
    rz = DEFAULT_TOPDOWN_RXYZ[2] + args.angle_sign * best["angle_rad"] + args.rz_offset
    approach_pose = [
        robot_xy[0],
        robot_xy[1],
        args.approach_z,
        DEFAULT_TOPDOWN_RXYZ[0],
        DEFAULT_TOPDOWN_RXYZ[1],
        float(rz),
    ]
    grasp_pose = None
    if args.grasp_z is not None:
        grasp_pose = [
            robot_xy[0],
            robot_xy[1],
            args.grasp_z,
            DEFAULT_TOPDOWN_RXYZ[0],
            DEFAULT_TOPDOWN_RXYZ[1],
            float(rz),
        ]

    cv2.imwrite("auto_pen_approach_edges.png", edges)
    cv2.imwrite(
        "auto_pen_approach_debug.png",
        overlay_visualization(color, candidates[: min(len(candidates), 10)]),
    )

    sock = connect_arm(args.arm_ip, args.arm_port)
    try:
        current_pose = get_current_pose(sock)
        plan = {
            "target": args.target,
            "current_pose_m_rad": current_pose,
            "candidate_count": len(candidates),
            "best_candidate": {
                "detector": best.get("detector", "opencv"),
                "center_xy": best["center_xy"],
                "angle_rad": best["angle_rad"],
                "area": best["area"],
                "aspect_ratio": best["aspect_ratio"],
                "extent": best["extent"],
                "score": best["score"],
                "confidence": best.get("confidence"),
            },
            "robot_xy_m": robot_xy,
            "approach_pose_m_rad": approach_pose,
            "grasp_pose_m_rad": grasp_pose,
            "calibration_mean_error_m": calib_meta.get("mean_error_m"),
            "debug_image": "auto_pen_approach_debug.png",
            "edges_image": "auto_pen_approach_edges.png",
        }
        print(json.dumps(plan, indent=2))

        if not args.execute:
            print("Dry run only. Re-run with --execute to move the arm.")
            return

        if args.grasp_z is None:
            move_pose(sock, approach_pose, args.speed, "move to object approach pose")
            print("Automatic object approach completed.")
            return

        set_gripper_position(sock, args.gripper_open)
        move_pose(sock, approach_pose, args.speed, "move above object")
        move_pose(sock, grasp_pose, args.speed, "descend to grasp pose")
        close_gripper(sock, args.gripper_speed, args.gripper_force)
        move_pose(sock, approach_pose, args.speed, "retreat")
        print("Automatic object pick completed.")
    finally:
        sock.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)
