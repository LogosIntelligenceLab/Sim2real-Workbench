"""Exercise an installed robot with optional cameras and a single left hand."""
from io import BytesIO
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from PIL import Image
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import HandState, RobotState
from sensor_msgs.msg import CompressedImage


def check(model=None, with_hand=False):
    domain = "170" if with_hand else ("168" if model is None else "169")
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_LOCALHOST_ONLY="1")
    binary = Path(get_package_prefix("robot_simulator")) / "lib/robot_simulator/simulator_node"
    args = [binary, "--robot", "demo_bot", "--duration", "35"]
    if model is not None:
        args.extend(["--model", model, "--hand", "none"])
    if with_hand:
        args.extend(["--hand", "two_axis"])
    ports = set()
    for name in ("state", "command", "viewer", "control"):
        while True:
            with socket.socket() as sock:
                sock.bind(("127.0.0.1", 0))
                port = sock.getsockname()[1]
            if port not in ports:
                ports.add(port)
                args.extend([f"--{name}-port", str(port)])
                break

    rclpy.init()
    node = rclpy.create_node("external_simulator_test")
    states, images, hands = [], [], []
    topic = "/sim/camera/tracking/image_raw/compressed"
    node.create_subscription(RobotState, "/sim/robot/state", states.append, 8)
    node.create_subscription(HandState, "/sim/hand/left/state", hands.append, 8)
    node.create_subscription(CompressedImage, topic, images.append, qos_profile_sensor_data)
    process = subprocess.Popen(args)
    try:
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            assert process.poll() is None, "simulator exited early"
            rclpy.spin_once(node, timeout_sec=.1)
            if len(states) > 20 and (model is not None or images) and (not with_hand or hands):
                break
        assert len(states) > 20 and states[-1].sim_time_ns > states[0].sim_time_ns
        state = states[-1]
        assert state.robot == "demo_bot" and state.source_kind == "simulator" and state.sim_time_valid
        assert state.joint_names == ["hip_joint", "knee_joint"]
        assert len(state.joint_pos) == len(state.joint_vel) == 2
        assert node.count_publishers("/sim/hand/right/state") == 0
        assert node.count_subscribers("/sim/hand/right/command") == 0
        if with_hand:
            assert hands and hands[-1].robot == state.robot and hands[-1].name == "left_hand"
            assert hands[-1].joint_names == ["bend", "spread"]
            assert len(hands[-1].joint_pos) == len(hands[-1].joint_vel) == 2
            assert node.count_subscribers("/sim/hand/left/command") == 1
        else:
            assert not hands and node.count_publishers("/sim/hand/left/state") == 0
            assert node.count_subscribers("/sim/hand/left/command") == 0
        if model is None:
            assert images
            with Image.open(BytesIO(images[-1].data)) as image:
                assert image.format == "JPEG" and image.size == (640, 480)
                assert all(high - low > 30 for low, high in image.convert("RGB").getextrema()), "blank frame"
        else:
            assert not images and node.count_publishers(topic) == 0
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise
        finally:
            node.destroy_node()
            rclpy.shutdown()
    assert process.returncode == 0


if __name__ == "__main__":
    check()
    tree = ET.parse(Path(get_package_share_directory("demo_bot")) / "simulation.xml")
    for parent in tree.iter():
        for camera in parent.findall("camera"):
            parent.remove(camera)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "no_cameras.xml"
        tree.write(path)
        check(path)
    check(with_hand=True)
    print("Demo simulator passed with tracking JPEG, no cameras and a left-only hand")
