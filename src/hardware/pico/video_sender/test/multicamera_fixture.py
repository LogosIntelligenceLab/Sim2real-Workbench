#!/usr/bin/env python3
"""Publish three distinct JPEG fixtures in an isolated ROS domain for PICO checks."""

import argparse
import os
import time

import av
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain', type=int, default=185)
    parser.add_argument('--seconds', type=float, default=120)
    options = parser.parse_args()
    if not 1 <= options.domain <= 232 or options.seconds <= 0:
        parser.error('use an isolated domain from 1 to 232 and a positive duration')
    os.environ.pop('CYCLONEDDS_URI', None)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init(domain_id=options.domain)
    node = rclpy.create_node('pico_multicamera_fixture')
    fixtures = []
    for index, name in enumerate(('head_rgb', 'left_wrist_rgb', 'right_wrist_rgb')):
        pixels = np.full((240, 320, 3), 15, dtype=np.uint8)
        pixels[:, :, index] = 240
        encoder = av.CodecContext.create('mjpeg', 'w')
        encoder.width, encoder.height, encoder.pix_fmt = 320, 240, 'yuvj420p'
        frame = av.VideoFrame.from_ndarray(pixels, format='rgb24')
        payload = b''.join(bytes(packet) for packet in encoder.encode(frame))
        payload += b''.join(bytes(packet) for packet in encoder.encode(None))
        message = CompressedImage(format='jpeg', data=payload)
        publisher = node.create_publisher(CompressedImage,
            f'/camera/{name}/image_raw/compressed', qos_profile_sensor_data)
        fixtures.append((publisher, message))

    def publish():
        stamp = node.get_clock().now().to_msg()
        for publisher, message in fixtures:
            message.header.stamp = stamp
            publisher.publish(message)

    timer = node.create_timer(1 / 30, publish)
    print(f'Three RGB JPEG fixtures ready on isolated domain {options.domain}', flush=True)
    try:
        deadline = time.monotonic() + options.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_timer(timer)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
