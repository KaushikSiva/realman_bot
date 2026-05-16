import argparse
import json
import socket
import sys
import time

try:
    from Robotic_Arm.rm_robot_interface import RoboticArm, rm_thread_mode_e
    RMAPI2_IMPORT_ERROR = None
except Exception as exc:  # pragma: no cover - platform dependent
    RoboticArm = None
    rm_thread_mode_e = None
    RMAPI2_IMPORT_ERROR = exc


ARM_IP = "192.168.127.19"
ARM_PORT = 8080
DEFAULT_TOPDOWN_RXYZ = [3.14, 0.0, 0.0]


def parse_args():
    parser = argparse.ArgumentParser(
        description="Simple RM_API2-only top-down grasp sequence."
    )
    parser.add_argument("--arm-ip", default=ARM_IP, help="Arm controller IP.")
    parser.add_argument("--arm-port", type=int, default=ARM_PORT, help="Arm controller port.")
    parser.add_argument("--x", type=float, required=True, help="Target x in meters.")
    parser.add_argument("--y", type=float, required=True, help="Target y in meters.")
    parser.add_argument("--z", type=float, required=True, help="Target grasp z in meters.")
    parser.add_argument(
        "--above-offset",
        type=float,
        default=0.10,
        help="Vertical clearance above target in meters.",
    )
    parser.add_argument("--rx", type=float, default=DEFAULT_TOPDOWN_RXYZ[0], help="Target rx in radians.")
    parser.add_argument("--ry", type=float, default=DEFAULT_TOPDOWN_RXYZ[1], help="Target ry in radians.")
    parser.add_argument("--rz", type=float, default=DEFAULT_TOPDOWN_RXYZ[2], help="Target rz in radians.")
    parser.add_argument("--speed", type=int, default=20, help="Move speed percentage.")
    parser.add_argument("--gripper-open", type=int, default=1000, help="Gripper open position.")
    parser.add_argument("--gripper-speed", type=int, default=500, help="Gripper speed.")
    parser.add_argument("--gripper-force", type=int, default=500, help="Gripper close force.")
    parser.add_argument(
        "--close-mode",
        choices=["pick", "pick_on", "position"],
        default="pick_on",
        help="How to close the gripper at the grasp pose.",
    )
    parser.add_argument(
        "--close-position",
        type=int,
        default=0,
        help="Used only with --close-mode position.",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Actually execute the grasp sequence.",
    )
    return parser.parse_args()


def connect_arm(ip, port):
    if RMAPI2_IMPORT_ERROR is not None:
        return connect_arm_socket(ip, port)
    robot = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
    handle = robot.rm_create_robot_arm(ip, port)
    if handle.id == -1:
        raise RuntimeError(f"Failed to connect to arm at {ip}:{port}")
    return robot


def connect_arm_socket(ip, port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.connect((ip, port))
    sock.settimeout(10)
    return sock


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


def extract_field(payload, name):
    if isinstance(payload, dict):
        if name in payload:
            return payload[name]
        for value in payload.values():
            found = extract_field(value, name)
            if found is not None:
                return found
    elif isinstance(payload, list):
        for value in payload:
            found = extract_field(value, name)
            if found is not None:
                return found
    return None


def encode_pose(pose):
    return [
        int(round(pose[0] * 1_000_000)),
        int(round(pose[1] * 1_000_000)),
        int(round(pose[2] * 1_000_000)),
        int(round(pose[3] * 1000)),
        int(round(pose[4] * 1000)),
        int(round(pose[5] * 1000)),
    ]


def get_current_pose(robot):
    if isinstance(robot, socket.socket):
        state = send_cmd(robot, {"command": "get_current_arm_state"})
        pose = extract_field(state, "pose")
        if pose is None:
            raise RuntimeError(f"Could not find pose in state response: {state}")
        return pose
    ret, state = robot.rm_get_current_arm_state()
    if ret != 0:
        raise RuntimeError(f"rm_get_current_arm_state failed with code {ret}")
    return state["pose"]


def check(code, step):
    if code != 0:
        raise RuntimeError(f"{step} failed with code {code}")


def close_gripper(robot, mode, speed, force, position):
    if isinstance(robot, socket.socket):
        if mode == "pick":
            response = send_cmd(
                robot,
                {
                    "command": "set_gripper_pick",
                    "speed": speed,
                    "force": force,
                    "block": True,
                },
            )
        elif mode == "pick_on":
            response = send_cmd(
                robot,
                {
                    "command": "set_gripper_pick_on",
                    "speed": speed,
                    "force": force,
                    "block": True,
                },
            )
        else:
            response = send_cmd(
                robot,
                {
                    "command": "set_gripper_position",
                    "position": position,
                    "block": True,
                },
            )
        if not response.get("state", False):
            raise RuntimeError(f"close gripper failed: {response}")
        time.sleep(2)
        drain(robot)
        return
    if mode == "pick":
        check(robot.rm_set_gripper_pick(speed, force, True, 10), "close gripper (pick)")
    elif mode == "pick_on":
        check(
            robot.rm_set_gripper_pick_on(speed, force, True, 10),
            "close gripper (pick_on)",
        )
    else:
        check(
            robot.rm_set_gripper_position(position, True, 10),
            "close gripper (position)",
        )


def open_gripper(robot, position):
    if isinstance(robot, socket.socket):
        response = send_cmd(
            robot,
            {
                "command": "set_gripper_position",
                "position": position,
                "block": True,
            },
        )
        if not response.get("state", False):
            raise RuntimeError(f"open gripper failed: {response}")
        time.sleep(2)
        drain(robot)
        return
    check(robot.rm_set_gripper_position(position, True, 10), "open gripper")


def move_pose(robot, pose, speed, step):
    if isinstance(robot, socket.socket):
        response = send_cmd(
            robot,
            {
                "command": "movej_p",
                "pose": encode_pose(pose),
                "v": speed,
                "r": 0,
                "trajectory_connect": 0,
            },
        )
        if not response.get("receive_state", False):
            raise RuntimeError(f"{step} failed: {response}")
        time.sleep(4)
        drain(robot)
        return
    check(robot.rm_movej_p(pose, speed, 0, 0, 1), step)


def main():
    args = parse_args()

    above_pose = [
        args.x,
        args.y,
        args.z + args.above_offset,
        args.rx,
        args.ry,
        args.rz,
    ]
    grasp_pose = [args.x, args.y, args.z, args.rx, args.ry, args.rz]

    robot = connect_arm(args.arm_ip, args.arm_port)
    try:
        current_pose = get_current_pose(robot)
        plan = {
            "current_pose": current_pose,
            "above_pose": above_pose,
            "grasp_pose": grasp_pose,
            "gripper_close_mode": args.close_mode,
        }
        print(json.dumps(plan, indent=2))

        if not args.execute:
            print("Dry run only. Re-run with --execute to move the arm.")
            return

        open_gripper(robot, args.gripper_open)
        move_pose(robot, above_pose, args.speed, "move above target")
        move_pose(robot, grasp_pose, args.speed, "descend to target")
        close_gripper(
            robot,
            args.close_mode,
            args.gripper_speed,
            args.gripper_force,
            args.close_position,
        )
        move_pose(robot, above_pose, args.speed, "retreat")
        print("Grasp sequence completed.")
    finally:
        if isinstance(robot, socket.socket):
            robot.close()
        else:
            robot.rm_delete_robot_arm()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)
