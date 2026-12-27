"""Build an independent driver and exercise the installed camera node entirely on loopback."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String


def stamp(message):
    return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec


def check_stream(command, rgbd=False):
    os.environ.update(ROS_DOMAIN_ID="181", ROS_LOCALHOST_ONLY="1")
    os.environ.pop("ROS_NAMESPACE", None)
    os.environ.pop("CYCLONEDDS_URI", None)
    rclpy.init(args=[])
    node = rclpy.create_node("camera_extension_test")
    images, compressed, metadata = {}, {}, {}

    depths, infos, infrared, depth_meta = {}, {}, {}, {}

    def on_metadata(message, storage=metadata):
        data = json.loads(message.data)
        storage[data["header_timestamp_ns"]] = data

    prefix = "/camera/bench_rgb/"
    node.create_subscription(Image, prefix + "image_raw", lambda m: images.update({stamp(m): m}), qos_profile_sensor_data)
    node.create_subscription(CompressedImage, prefix + "image_raw/compressed",
                             lambda m: compressed.update({stamp(m): m}), qos_profile_sensor_data)
    node.create_subscription(String, prefix + "frame_metadata", on_metadata, qos_profile_sensor_data)
    if rgbd:
        command = [*command, "--option", "rgbd=1"]
        for topic, kind, storage in (("depth/image_raw", Image, depths), ("depth/camera_info", CameraInfo, infos),
                                     ("ir/image_raw", Image, infrared)):
            node.create_subscription(kind, prefix + topic, lambda m, data=storage: data.update({stamp(m): m}),
                                     qos_profile_sensor_data)
        node.create_subscription(String, prefix + "depth/frame_metadata", lambda m: on_metadata(m, depth_meta),
                                 qos_profile_sensor_data)
    process = subprocess.Popen(command)
    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.2)
            common = images.keys() & compressed.keys() & metadata.keys()
            if rgbd:
                common &= depths.keys() & infos.keys() & infrared.keys() & depth_meta.keys()
            if len(common) >= 3:
                break
        else:
            raise AssertionError(f"camera exited or no synchronized frames: {process.poll()}")
        timestamps = sorted(common)
        key = timestamps[-1]
        raw, jpeg, meta = images[key], compressed[key], metadata[key]
        assert key > 0 and raw.header == jpeg.header and raw.header.frame_id == "test_optical"
        assert raw.encoding == "bgr8" and (raw.width, raw.height) == (64, 48)
        assert bytes(raw.data) == bytes([10, 20, 100]) * (64 * 48)
        assert "jpeg" in jpeg.format and bytes(jpeg.data[:2]) == b"\xff\xd8" and bytes(jpeg.data[-2:]) == b"\xff\xd9"
        assert meta["pipeline"] == "pattern" and meta["pixel_format"] == "RGB8"
        assert meta["sequence"] == meta["driver_sequence"] > metadata[timestamps[0]]["sequence"]
        assert not any(name.startswith("v4l2_") for name in meta)
        if rgbd:
            depth, info, ir = depths[key], infos[key], infrared[key]
            assert depth.header == info.header and depth.header.frame_id == "bench_rgb_depth_camera_optical_frame"
            assert (depth.width, depth.height, depth.step, depth.encoding) == (32, 24, 64, "16UC1")
            assert not depth.is_bigendian and bytes(depth.data) == bytes([232, 3]) * (32 * 24)
            assert (info.width, info.height, info.k[0], info.p[6]) == (32, 24, 100, 12)
            assert ir.encoding == "mono8" and bytes(ir.data) == bytes([42]) * (32 * 24)
            assert depth_meta[key]["stream_id"] != meta["stream_id"]
            assert depth_meta[key]["width"] == 32 and depth_meta[key]["sequence"] == meta["sequence"]
            assert node.count_publishers(prefix + "depth/image_raw/compressed") == 0
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise
        node.destroy_node()
        rclpy.shutdown()
    assert process.returncode == 0


def main():
    cmake, prefix, hardware_dir = sys.argv[1:]
    prefix = Path(prefix)
    bridge = prefix / "lib/robot_camera/camera_node"
    source = Path(__file__).resolve().parents[1] / "examples/pattern"
    with tempfile.TemporaryDirectory(prefix="camera-extension-") as temp:
        build, plugin = Path(temp) / "build", Path(temp) / "installed"
        subprocess.run([cmake, "-S", source, "-B", build, f"-DPython3_EXECUTABLE={sys.executable}",
                        f"-Drobot_camera_DIR={prefix}/share/robot_camera/cmake",
                        f"-Drobot_hardware_DIR={hardware_dir}", f"-DCMAKE_INSTALL_PREFIX={plugin}"], check=True)
        subprocess.run([cmake, "--build", build, "--target", "install"], check=True)
        # Only the installed test package and the independently built overlay provide drivers.
        os.environ["AMENT_PREFIX_PATH"] = os.pathsep.join([str(plugin), str(prefix)])
        drivers = subprocess.check_output([bridge, "--list-drivers"], text=True).splitlines()
        assert {"pattern", "uvc", "sv1"} <= set(drivers)
        for driver in ("uvc", "sv1"):
            subprocess.run([bridge, "--driver", driver, "--check-driver"], check=True)
        # A matching marker and filename cannot turn a different factory into this driver.
        marker = plugin / "share/ament_index/resource_index/robot_camera_drivers/renamed"
        marker.write_text("1")
        (plugin / "lib/librobot_camera_driver_renamed.so").symlink_to("librobot_camera_driver_pattern.so")
        old = subprocess.run([bridge, "--driver", "renamed", "--check-driver"], capture_output=True, text=True)
        assert old.returncode == 1 and "Unsupported driver ABI" in old.stderr
        marker.write_text("2")
        mismatch = subprocess.run([bridge, "--driver", "renamed", "--check-driver"], capture_output=True, text=True)
        assert mismatch.returncode == 1 and "Incompatible driver factory" in mismatch.stderr
        config = Path(temp) / "color.txt"
        config.write_text("100 20 10\n")
        command = [bridge, "--driver", "pattern", "--camera", "bench_rgb", "--frame-id", "test_optical",
                   "--width", "64", "--height", "48", "--fps", "20", "--driver-config", config]
        subprocess.run([*command, "--check-driver"], check=True)
        for invalid in (["--driver", "../pattern"], ["--driver", "absent"], ["--driver", "uvc", "--camera", "x"],
                        ["--driver", "uvc", "--camera", "x", "--option", "usb_id=bad"],
                        ["--driver", "uvc", "--camera", "x", "--device", "/dev/null", "--option", "init_helper=/bin/true"],
                        ["--driver", "sv1", "--camera", "x", "--device", "/dev/null", "--option", "init_helper=/missing"]):
            assert subprocess.run([bridge, *invalid, "--check-driver"]).returncode == 1
        for options in (["--option", "rgbd=1"] * 2, ["--option", "unknown=1"]):
            assert subprocess.run([*command, *options, "--check-driver"]).returncode == 1
        check_stream(command)
        check_stream(command, rgbd=True)
        config.write_text("500 20 10\n")
        assert subprocess.run([*command, "--check-driver"]).returncode == 1


if __name__ == "__main__":
    main()
