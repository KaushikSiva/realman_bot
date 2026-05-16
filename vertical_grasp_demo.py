import argparse
import json
import sys
import urllib.request
from pathlib import Path

import cv2
import numpy as np
from Robotic_Arm.rm_robot_interface import RoboticArm, rm_thread_mode_e

try:
    from vertical_grab.interface import vertical_catch
except ImportError:  # pragma: no cover - runtime environment dependent
    vertical_catch = None


ARM_IP = "192.168.127.19"
ARM_PORT = 8080
DEFAULT_DEPTH_URL = (
    "http://192.168.127.113:9090/snapshot?topic=/chest_depth_cam/depth/image_raw"
)
DEFAULT_INTRINSICS = {
    "fx": 606.9906005859375,
    "fy": 607.466552734375,
    "ppx": 325.2737121582031,
    "ppy": 247.56326293945312,
    "height": 480,
    "width": 640,
    "depth_scale": 0.0010000000474974513,
}
DEFAULT_GRIPPER_LENGTH_M = 0.165
DEFAULT_VERTICAL_RXYZ = [3.14, 0.0, 0.0]
DEFAULT_ROTATION_MATRIX = [
    [0.012391991619246201, 0.9775253241173848, -0.21045350853076827],
    [-0.9998988955501277, 0.01358205757415265, 0.0042102719255664445],
    [0.006974039098208998, 0.21038005709014823, 0.9775948007008847],
]
DEFAULT_TRANSLATION_VECTOR = [
    -0.06864240753156699,
    0.0435019505437101,
    -0.0005546366642718483,
]


def parse_args():
    parser = argparse.ArgumentParser(
        description="RealMan vertical grasp demo based on the official vertical-grasp SDK."
    )
    parser.add_argument("--mask", required=True, help="Path to a single-channel mask image.")
    parser.add_argument(
        "--depth-image",
        help="Optional local depth image path. If omitted, the script fetches --depth-url.",
    )
    parser.add_argument(
        "--depth-url",
        default=DEFAULT_DEPTH_URL,
        help="Depth snapshot URL from web_video_server.",
    )
    parser.add_argument(
        "--center",
        nargs=2,
        type=int,
        metavar=("X", "Y"),
        help="Optional grasp center in pixels. Defaults to mask centroid.",
    )
    parser.add_argument("--arm-ip", default=ARM_IP, help="RealMan arm IP.")
    parser.add_argument("--arm-port", type=int, default=ARM_PORT, help="RealMan arm port.")
    parser.add_argument(
        "--speed",
        type=int,
        default=20,
        help="Arm move speed percentage used for execute mode.",
    )
    parser.add_argument(
        "--gripper-speed",
        type=int,
        default=500,
        help="Gripper speed used for open/close in execute mode.",
    )
    parser.add_argument(
        "--gripper-force",
        type=int,
        default=500,
        help="Gripper force used for close in execute mode.",
    )
    parser.add_argument(
        "--gripper-length-m",
        type=float,
        default=DEFAULT_GRIPPER_LENGTH_M,
        help="Gripper length in meters.",
    )
    parser.add_argument(
        "--use-point-depth",
        action="store_true",
        help="Use point depth instead of average depth in vertical_catch.",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Actually move the arm and actuate the gripper. Default is dry-run.",
    )
    return parser.parse_args()


def require_vertical_grab():
    if vertical_catch is None:
        raise RuntimeError(
            "vertical_grab is not installed. Install RealMan's vertical-grasp SDK first."
        )


def read_image_from_url(url, flags):
    with urllib.request.urlopen(url) as response:
        data = response.read()
    arr = np.frombuffer(data, dtype=np.uint8)
    image = cv2.imdecode(arr, flags)
    if image is None:
        raise RuntimeError(f"Failed to decode image from URL: {url}")
    return image


def load_depth_image(path, url):
    if path:
        image = cv2.imread(path, cv2.IMREAD_UNCHANGED)
        if image is None:
            raise RuntimeError(f"Failed to read depth image: {path}")
        return image
    return read_image_from_url(url, cv2.IMREAD_UNCHANGED)


def load_mask(path):
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError(f"Failed to read mask image: {path}")
    return image


def compute_mask_center(mask):
    moments = cv2.moments(mask)
    if moments["m00"] == 0:
        raise RuntimeError("Mask is empty; cannot compute grasp center.")
    center_x = int(moments["m10"] / moments["m00"])
    center_y = int(moments["m01"] / moments["m00"])
    return [center_x, center_y]


def connect_arm(ip, port):
    robot = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
    handle = robot.rm_create_robot_arm(ip, port)
    if handle.id == -1:
        raise RuntimeError(f"Failed to connect to arm at {ip}:{port}")
    return robot


def get_current_pose(robot):
    ret, state = robot.rm_get_current_arm_state()
    if ret != 0:
        raise RuntimeError(f"rm_get_current_arm_state failed with code {ret}")
    return state["pose"]


def execute_grasp(robot, above_pose, angle_pose, final_pose, speed, gripper_speed, gripper_force):
    check(robot.rm_set_gripper_release(gripper_speed, True, 10), "open gripper")
    check(robot.rm_movej_p(above_pose, speed, 0, 0, 1), "move above object")
    check(robot.rm_movej_p(angle_pose, speed, 0, 0, 1), "align to object")
    check(robot.rm_movej_p(final_pose, speed, 0, 0, 1), "move to grasp pose")
    check(
        robot.rm_set_gripper_pick_on(gripper_speed, gripper_force, True, 10),
        "close gripper",
    )
    check(robot.rm_movej_p(above_pose, speed, 0, 0, 1), "retreat")


def check(code, step):
    if code != 0:
        raise RuntimeError(f"{step} failed with code {code}")


def main():
    args = parse_args()
    require_vertical_grab()

    mask = load_mask(Path(args.mask))
    depth_image = load_depth_image(args.depth_image, args.depth_url)
    center = args.center if args.center else compute_mask_center(mask)

    if mask.shape[:2] != depth_image.shape[:2]:
        raise RuntimeError(
            f"Mask shape {mask.shape[:2]} does not match depth shape {depth_image.shape[:2]}"
        )

    robot = connect_arm(args.arm_ip, args.arm_port)
    try:
        current_pose = get_current_pose(robot)
        above_pose, angle_pose, final_pose = vertical_catch(
            center,
            mask,
            depth_image,
            DEFAULT_INTRINSICS,
            current_pose,
            args.gripper_length_m,
            DEFAULT_VERTICAL_RXYZ,
            DEFAULT_ROTATION_MATRIX,
            DEFAULT_TRANSLATION_VECTOR,
            args.use_point_depth,
        )

        result = {
            "center": center,
            "current_pose": current_pose,
            "above_object_pose": above_pose,
            "correct_angle_pose": angle_pose,
            "finally_pose": final_pose,
        }
        print(json.dumps(result, indent=2))

        if args.execute:
            execute_grasp(
                robot,
                above_pose,
                angle_pose,
                final_pose,
                args.speed,
                args.gripper_speed,
                args.gripper_force,
            )
            print("Grasp sequence completed.")
        else:
            print("Dry run only. Re-run with --execute to move the arm.")
    finally:
        robot.rm_delete_robot_arm()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:  # pragma: no cover - top-level CLI
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)
