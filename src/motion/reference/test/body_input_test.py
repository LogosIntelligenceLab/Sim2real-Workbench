"""Drive native Reference with a device-independent publisher in an isolated ROS domain."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid

os.environ.update(ROS_DOMAIN_ID="174", ROS_LOCALHOST_ONLY="1")
os.environ.pop("CYCLONEDDS_URI", None)
import rclpy
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import HumanBodyInput, HumanBodyReference, RobotReference

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "retarget/test"))
from human_fixture import body


def exercise(node, binary, root, with_hands):
    config = root / "configs/robots/g1/retarget/gmr.json"
    topic = "/human/body_input" if with_hands else "/lab/body"
    pub = node.create_publisher(HumanBodyInput, topic, qos_profile_sensor_data)
    humans, robots = [], []
    sub = node.create_subscription(HumanBodyReference, "/robot/body", humans.append, 32)
    ref = node.create_subscription(RobotReference, "/robot/reference", robots.append, 32)
    args = [binary, "--config", root / "configs/robots/g1/reference.yaml", "--target", "simulator",
            "--retarget-config", config, "--input-source", "body", "--initial-mode", "retarget",
            "--no-viewer", "--no-voice-prompts", "--actual-human-height", "1.75",
            "--min-link-height-align-strategy", "none"]
    args += ["--hand", "revo2"] if with_hands else ["--body-only", "--body-topic", topic]
    frame = HumanBodyInput()
    frame.header.frame_id = "human_z_up"
    frame.joint_names = json.loads(config.read_text())["body_joint_names"]
    frame.stream_id = str(uuid.uuid4())
    frame.left_hand_valid = with_hands
    frame.left_hand_rot6d_local = [1., 0., 0., 0., 1., 0.] * 15
    frame.right_hand_valid = False

    with tempfile.TemporaryFile(mode="w+") as log:
        child = subprocess.Popen(args, stdout=log, stderr=log)
        try:
            def pump(duration, publish=True):
                end = time.monotonic() + duration
                while time.monotonic() < end:
                    if child.poll() is not None:
                        log.seek(0)
                        raise AssertionError(log.read()[-2000:])
                    if publish:
                        frame.sequence += 1
                        frame.sample_timestamp_ns = time.monotonic_ns()
                        stamp = frame.header.stamp
                        stamp.sec, stamp.nanosec = divmod(time.time_ns(), 10**9)
                        frame.joint_poses = [float(v) for joint in body(frame.sequence) for v in joint]
                        pub.publish(frame)
                    until = time.monotonic() + .015
                    while time.monotonic() < until:
                        rclpy.spin_once(node, timeout_sec=.002)

            deadline = time.monotonic() + 12
            while (len(humans) < 5 or len(robots) < 5) and time.monotonic() < deadline:
                pump(.1)
            assert humans and robots and pub.get_subscription_count() == 1
            assert not node.count_subscribers("/pico/body_raw")
            assert not node.count_subscribers("/pico/controllers")
            human = humans[-1]
            assert human.source_stream_id == frame.stream_id and human.header.frame_id == "human_aligned_z_up"
            metadata = json.loads(human.configuration_json)
            assert metadata["input_topic"] == topic and metadata["input_source"] == "body"
            assert metadata["hand_source"] == ("tracked" if with_hands else "none")
            assert "pico_buffer" not in metadata
            assert len(robots[-1].joint_pos) == 29 and all(map(math.isfinite, robots[-1].joint_pos))
            if with_hands:
                assert human.left_hand_valid and human.left_hand_source == "tracked"
                assert not human.right_hand_valid
                assert {h.name: h.valid for h in robots[-1].hands} == {"left_hand": True, "right_hand": False}
                frame.left_hand_valid = False
                pump(.5)
                assert not humans[-1].left_hand_valid and not any(h.valid for h in robots[-1].hands)
            else:
                assert not robots[-1].hands
            pump(.8, False)
            frame.stream_id = str(uuid.uuid4())
            frame.sequence = 0
            pump(.7)
            assert humans[-1].source_stream_id == frame.stream_id
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            child.wait(timeout=6)
            node.destroy_subscription(sub)
            node.destroy_subscription(ref)
            node.destroy_publisher(pub)


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("standard_body_test")
    try:
        for hands in (False, True):
            exercise(node, sys.argv[1], Path(sys.argv[2]).resolve(), hands)
    finally:
        node.destroy_node()
        rclpy.shutdown()
