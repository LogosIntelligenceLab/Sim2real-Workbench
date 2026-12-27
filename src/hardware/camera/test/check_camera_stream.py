#!/usr/bin/env python3
"""Check a ROS JPEG stream, defaulting to the deployed head camera."""

import argparse
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/camera/head_rgb/image_raw/compressed")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node("sim2real_camera_deploy_check")
    stamps = set()

    def on_frame(message: CompressedImage) -> None:
        data = message.data
        if len(data) > 1000 and bytes(data[:2]) == b"\xff\xd8" and bytes(data[-2:]) == b"\xff\xd9":
            stamps.add((message.header.stamp.sec, message.header.stamp.nanosec))

    subscriber = node.create_subscription(
        CompressedImage,
        args.topic,
        on_frame,
        qos_profile_sensor_data,
    )
    try:
        deadline = time.monotonic() + 20
        while len(stamps) < 3 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
        if len(stamps) < 3:
            print(f"{subscriber.topic_name}: only {len(stamps)} valid JPEG frames in 20 s", file=sys.stderr)
            return 1
        print(f"{subscriber.topic_name}: 3 valid JPEG frames")
        return 0
    finally:
        node.destroy_subscription(subscriber)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
