import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

try:
    from cv_bridge import CvBridge
except ImportError as exc:  # pragma: no cover
    print(f"cv_bridge is required on the Orin: {exc}", file=sys.stderr)
    sys.exit(1)


DEFAULT_TOPIC = "/chest_depth_cam/depth/image_raw"


class DepthProbe(Node):
    def __init__(self, topic):
        super().__init__("depth_probe")
        self.bridge = CvBridge()
        self.latest = None
        self.subscription = self.create_subscription(
            Image, topic, self.on_image, qos_profile_sensor_data
        )

    def on_image(self, msg):
        self.latest = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")


def parse_args():
    parser = argparse.ArgumentParser(description="Probe depth at a pixel on the Orin.")
    parser.add_argument("x", type=int, help="Pixel x")
    parser.add_argument("y", type=int, help="Pixel y")
    parser.add_argument("--topic", default=DEFAULT_TOPIC, help="Depth image topic")
    parser.add_argument("--window", type=int, default=4, help="Median window radius")
    parser.add_argument("--timeout", type=float, default=5.0, help="Seconds to wait")
    return parser.parse_args()


def median_depth(image, x, y, radius):
    y0 = max(0, y - radius)
    y1 = min(image.shape[0], y + radius + 1)
    x0 = max(0, x - radius)
    x1 = min(image.shape[1], x + radius + 1)
    patch = image[y0:y1, x0:x1]
    valid = patch[patch > 0]
    if valid.size == 0:
        raise RuntimeError("No valid depth values near that pixel.")
    return int(valid.astype("int64").mean()), int(sorted(valid.tolist())[len(valid) // 2])


def main():
    args = parse_args()
    rclpy.init()
    node = DepthProbe(args.topic)
    deadline = time.time() + args.timeout
    try:
        while rclpy.ok() and node.latest is None and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.latest is None:
            raise RuntimeError("Timed out waiting for depth image.")

        image = node.latest
        if args.y < 0 or args.y >= image.shape[0] or args.x < 0 or args.x >= image.shape[1]:
            raise RuntimeError(f"Pixel ({args.x}, {args.y}) outside image shape {image.shape}")

        mean_depth, median = median_depth(image, args.x, args.y, args.window)
        print(
            {
                "topic": args.topic,
                "pixel": [args.x, args.y],
                "shape": list(image.shape),
                "mean_depth_raw": mean_depth,
                "median_depth_raw": median,
            }
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
