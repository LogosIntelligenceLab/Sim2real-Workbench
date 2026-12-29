#!/usr/bin/env python3
"""Check a ROS JPEG stream, defaulting to the deployed head camera."""

import argparse
import json
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/camera/head_rgb/image_raw/compressed")
    parser.add_argument("--metadata-topic", help="Require matching frame_metadata timestamps and a single publisher per topic")
    parser.add_argument("--frames", type=int, default=3)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.frames < 1:
        parser.error("--frames must be positive")
    rclpy.init()
    node = rclpy.create_node("sim2real_camera_deploy_check")
    stamps = set()
    metadata = set()

    def on_frame(message: CompressedImage) -> None:
        data = message.data
        if len(data) > 1000 and bytes(data[:2]) == b"\xff\xd8" and bytes(data[-2:]) == b"\xff\xd9":
            stamps.add(message.header.stamp.sec * 10**9 + message.header.stamp.nanosec)

    def on_metadata(message: String) -> None:
        data = json.loads(message.data)
        if not data.get("error") and data["header_timestamp_ns"] > 0:
            metadata.add(data["header_timestamp_ns"])

    subscriber = node.create_subscription(
        CompressedImage,
        args.topic,
        on_frame,
        qos_profile_sensor_data,
    )
    if args.metadata_topic:
        node.create_subscription(String, args.metadata_topic, on_metadata, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 20
        matched = set()
        while len(matched) < args.frames and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
            matched = stamps & metadata if args.metadata_topic else stamps
        if args.metadata_topic:
            for topic in (subscriber.topic_name, args.metadata_topic):
                count = node.count_publishers(topic)
                if count != 1:
                    print(f"{topic}: expected 1 publisher, found {count}", file=sys.stderr)
                    return 1
        if len(matched) < args.frames:
            print(f"{subscriber.topic_name}: only {len(matched)} valid frames in 20 s "
                  f"(JPEG={len(stamps)}, metadata={len(metadata)})", file=sys.stderr)
            return 1
        suffix = " with matching metadata" if args.metadata_topic else ""
        if len(matched) > 1:
            rate = (len(matched) - 1) * 1e9 / (max(matched) - min(matched))
            suffix += f" ({rate:.2f} Hz)"
        print(f"{subscriber.topic_name}: {len(matched)} valid JPEG frames{suffix}")
        return 0
    finally:
        node.destroy_subscription(subscriber)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
