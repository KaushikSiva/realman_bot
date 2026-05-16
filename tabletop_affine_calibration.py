import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np


DEFAULT_COLOR_URL = (
    "http://192.168.127.113:9090/snapshot?topic=/chest_depth_cam/color/image_raw"
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Create a tabletop pixel->robot XY affine calibration."
    )
    parser.add_argument(
        "--points",
        required=True,
        help="JSON file containing point correspondences.",
    )
    parser.add_argument(
        "--output",
        default="tabletop_affine_calibration.json",
        help="Output calibration JSON path.",
    )
    return parser.parse_args()


def load_points(path):
    data = json.loads(Path(path).read_text())
    points = data["points"] if isinstance(data, dict) and "points" in data else data
    if len(points) < 3:
        raise RuntimeError("Need at least 3 point correspondences.")

    image_pts = []
    robot_pts = []
    for item in points:
        image_pts.append(item["image_xy"])
        robot_pts.append(item["robot_xy"])
    return np.array(image_pts, dtype=np.float32), np.array(robot_pts, dtype=np.float32)


def main():
    args = parse_args()
    image_pts, robot_pts = load_points(args.points)
    matrix, inliers = cv2.estimateAffine2D(image_pts, robot_pts)
    if matrix is None:
        raise RuntimeError("Failed to estimate affine transform.")

    predicted = cv2.transform(image_pts.reshape(-1, 1, 2), matrix).reshape(-1, 2)
    errors = np.linalg.norm(predicted - robot_pts, axis=1)
    payload = {
        "image_to_robot_xy_affine": matrix.tolist(),
        "points": [
            {
                "image_xy": image_pts[i].tolist(),
                "robot_xy": robot_pts[i].tolist(),
                "error_m": float(errors[i]),
                "inlier": bool(inliers[i][0]) if inliers is not None else True,
            }
            for i in range(len(image_pts))
        ],
        "mean_error_m": float(errors.mean()),
        "max_error_m": float(errors.max()),
    }
    Path(args.output).write_text(json.dumps(payload, indent=2))
    print(json.dumps(payload, indent=2))


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)
