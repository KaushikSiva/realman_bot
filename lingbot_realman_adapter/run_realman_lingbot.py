import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import yaml

from lingbot_realman_adapter.camera_io import fetch_rgb_image, safe_fetch_rgb_image
from lingbot_realman_adapter.policy_client import LingBotWebsocketClient
from lingbot_realman_adapter.realman_transport import RealmanJsonArm


def parse_args():
    parser = argparse.ArgumentParser(
        description="Run a RealMan RS2 adapter against a LingBot websocket policy server."
    )
    parser.add_argument("--config", required=True, help="Path to YAML runtime config.")
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Actually execute returned actions. Default is dry-run.",
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=1,
        help="Number of policy steps to run before exit.",
    )
    return parser.parse_args()


def load_config(path: str):
    return yaml.safe_load(Path(path).read_text())


def build_images(camera_cfg: dict):
    top = fetch_rgb_image(camera_cfg["top_url"])
    left = safe_fetch_rgb_image(camera_cfg.get("left_wrist_url", ""))
    right = safe_fetch_rgb_image(camera_cfg.get("right_wrist_url", ""))

    if camera_cfg.get("duplicate_top_if_missing", True):
        if left is None:
            left = top.copy()
        if right is None:
            right = top.copy()

    if left is None or right is None:
        raise RuntimeError("Could not fetch all required camera images.")

    return {
        "base_0_rgb": top,
        "left_wrist_0_rgb": left,
        "right_wrist_0_rgb": right,
    }


def summarize_observation(obs: dict):
    return {
        "prompt": obs["prompt"],
        "state_shape": list(obs["state"].shape),
        "base_0_rgb_shape": list(obs["image"]["base_0_rgb"].shape),
        "left_wrist_0_rgb_shape": list(obs["image"]["left_wrist_0_rgb"].shape),
        "right_wrist_0_rgb_shape": list(obs["image"]["right_wrist_0_rgb"].shape),
    }


def extract_primary_action(response: dict):
    action = response.get("action")
    if action is None:
        raise RuntimeError(f"LingBot response did not contain 'action': {response.keys()}")
    action = np.asarray(action)
    if action.ndim == 1:
        first = action
    else:
        first = action[0]
    if first.shape[0] < 8:
        raise RuntimeError(f"Expected at least 8 action dims, got {first.shape[0]}")
    arm_joints = [float(v) for v in first[:7]]
    gripper_scalar = float(first[7])
    return arm_joints, gripper_scalar


def main():
    args = parse_args()
    cfg = load_config(args.config)

    policy_cfg = cfg["policy"]
    robot_cfg = cfg["robot"]
    camera_cfg = cfg["cameras"]
    runtime_cfg = cfg["runtime"]

    policy = LingBotWebsocketClient(policy_cfg["host"], int(policy_cfg["port"]))
    robot = RealmanJsonArm(robot_cfg["arm_ip"], int(robot_cfg["arm_port"]))
    try:
        print("LingBot metadata:", json.dumps(policy.metadata, indent=2))
        policy.reset(policy_cfg["robo_name"])

        for step_idx in range(args.steps):
            images = build_images(camera_cfg)
            state = np.asarray(robot.get_state_vector_compat(), dtype=np.float32)
            observation = {
                "image": images,
                "state": state,
                "prompt": [policy_cfg["prompt"]],
            }

            if runtime_cfg.get("print_observation_summary", True):
                print(
                    json.dumps(
                        {"step": step_idx, "observation": summarize_observation(observation)},
                        indent=2,
                    )
                )

            response = policy.infer(observation)
            arm_joints, gripper_scalar = extract_primary_action(response)
            plan = {
                "step": step_idx,
                "server_timing": response.get("server_timing"),
                "arm_joints_deg": arm_joints,
                "gripper_scalar": gripper_scalar,
            }
            print(json.dumps(plan, indent=2))

            if args.execute:
                if runtime_cfg.get("execute_gripper", True):
                    target = (
                        robot_cfg["gripper_open_position"]
                        if gripper_scalar >= 0.5
                        else robot_cfg["gripper_closed_position"]
                    )
                    robot.set_gripper_position(int(target))
                robot.movej(arm_joints, int(robot_cfg["command_speed"]))

            sleep_s = 1.0 / max(float(runtime_cfg.get("loop_hz", 2.0)), 0.1)
            time.sleep(sleep_s)
    finally:
        robot.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)
