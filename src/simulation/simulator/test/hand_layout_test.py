"""Check an independently registered asymmetric hand pair with the native simulator."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
from urllib.request import Request, urlopen

os.environ.update(ROS_DOMAIN_ID="177", ROS_LOCALHOST_ONLY="1")
os.environ.pop("CYCLONEDDS_URI", None)

import rclpy
from robot_interfaces.msg import HandCommand, HandState


def register(prefix):
    package = prefix / "share/lab_fixture"
    (package / "hands").mkdir(parents=True)
    robot = dict(schema_version=1, robot="lab", vendor="test", asset="lab_body",
                 root_body="base", joints=["arm"])
    (package / "robot.json").write_text(json.dumps(robot))
    left = dict(joints=["curl", "spread"], lower=[0., -.5], upper=[1., .5], rest=[.1, 0.])
    right = dict(joints=["pinch"], lower=[-.3], upper=[.8], rest=[.2])
    hand = dict(schema_version=1, robot="lab", body_asset="lab_body", id="mixed",
                asset="lab_tools", simulation_model="mixed.xml", left=left, right=right)
    (package / "hands/lab_mixed.json").write_text(json.dumps(hand))
    for family, key in (("robot_bodies", "lab"), ("robot_hand_assemblies", "lab_mixed")):
        marker = prefix / "share/ament_index/resource_index" / family / key
        marker.parent.mkdir(parents=True)
        marker.write_text("lab_fixture")

    names = left["joints"] + right["joints"]
    links = "".join(f'<body><joint name="{name}" damping=".1"/>'
                    '<inertial pos="0 0 0" mass="1" diaginertia=".03 .03 .03"/></body>'
                    for name in ["arm", *names])
    actuators = "".join(f'<position name="{name}" joint="{name}" kp="40" kv="3"/>' for name in names)
    model = ('<mujoco><option gravity="0 0 0"/><worldbody><body name="base" pos="0 0 2.4">'
             '<freejoint name="floating_base_joint"/><geom type="sphere" size=".1"/>'
             f'{links}</body></worldbody><actuator><motor name="arm" joint="arm"/>'
             f'{actuators}</actuator></mujoco>')
    (package / "mixed.xml").write_text(model)
    wrong = package / "wrong.xml"
    wrong.write_text(model.replace('name="curl" joint="curl"', 'name="curl" joint="spread"'))
    motor = package / "motor.xml"
    motor.write_text(model.replace('<position name="curl" joint="curl" kp="40" kv="3"/>',
                                   '<motor name="curl" joint="curl"/>'))
    limited = package / "limited.xml"
    limited.write_text(model.replace('<position name="curl"', '<position name="curl" ctrlrange="0 .5"'))
    unstable = package / "unstable.xml"
    unstable.write_text(model.replace('gravity="0 0 0"', 'gravity="0 0 1e14"'))
    return wrong, motor, limited, unstable


def run(binary, prefix):
    wrong, motor, limited, unstable = register(prefix)
    env = dict(os.environ, AMENT_PREFIX_PATH=str(prefix) + os.pathsep + os.environ["AMENT_PREFIX_PATH"])
    command = [binary, "--robot", "lab", "--hand", "mixed", "--duration", "30"]
    ports = {}
    for role in ("state", "command", "viewer", "control"):
        while role not in ports:
            with socket.socket() as sock:
                sock.bind(("127.0.0.1", 0))
                port = sock.getsockname()[1]
            if port not in ports.values():
                ports[role] = port
        command.extend([f"--{role}-port", str(ports[role])])
    for flags, reason in [(["--model", wrong], "hand joint/actuator"),
                          (["--model", motor], "joint position servo"),
                          (["--model", limited], "exceeds simulator limits"),
                          (["--body-only"], "Conflicting"), (["--scene", "scene_001"], "No scene")]:
        attempt = subprocess.run([*command, *flags], env=env, capture_output=True, text=True, timeout=5)
        assert attempt.returncode != 0 and reason in attempt.stderr, attempt

    bad = subprocess.run([*command, "--model", unstable], env=env, capture_output=True, text=True, timeout=15)
    assert bad.returncode != 0 and "Unstable MuJoCo model" in bad.stderr, bad

    rclpy.init()
    node = rclpy.create_node("hand_layout_check")
    left, right = [], []
    node.create_subscription(HandState, "/sim/hand/left/state", left.append, 16)
    node.create_subscription(HandState, "/sim/hand/right/state", right.append, 16)
    pub = node.create_publisher(HandCommand, "/sim/hand/left/command", 8)
    child = subprocess.Popen(command, env=env)

    def update(check, target=None):
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            assert child.poll() is None
            if target is not None:
                target.header.stamp = node.get_clock().now().to_msg()
                pub.publish(target)
            rclpy.spin_once(node, timeout_sec=.02)
            if check():
                return
        raise AssertionError((left[-1:], right[-1:]))

    try:
        update(lambda: left and right and pub.get_subscription_count())
        assert left[-1].robot == right[-1].robot == "lab"
        assert left[-1].joint_names == ["curl", "spread"] and right[-1].joint_names == ["pinch"]
        assert abs(left[-1].joint_pos[0] - .1) < .001 and abs(right[-1].joint_pos[0] - .2) < .001
        for names, pos in [(["spread", "curl"], [.8, .2]), (["curl", "spread"], [.8, -.8]),
                           (["curl", "spread"], [.8])]:
            start = len(left)
            update(lambda: len(left) > start + 8, HandCommand(joint_names=names, joint_pos=pos))
            assert all(abs(m.joint_pos[0] - .1) < .001 for m in left[start:])
        target = HandCommand(joint_names=["curl", "spread"], joint_pos=[.8, -.3])
        update(lambda: left[-1].joint_pos[0] > .78 and left[-1].joint_pos[1] < -.28, target)
        start = len(left)
        update(lambda: len(left) > start + 23)
        assert left[-1].joint_pos[0] > .78 and abs(right[-1].joint_pos[0] - .2) < .001
        stream = left[-1].stream_id
        target.header.stamp = node.get_clock().now().to_msg()
        with urlopen(Request(f"http://127.0.0.1:{ports['control']}/reset?request_id=hands",
                             method="POST"), timeout=5) as response:
            assert json.load(response)["ok"]
        update(lambda: left[-1].stream_id != stream)
        start = len(left) - 1
        pub.publish(target)  # A late command from the old stream must not undo reset.
        update(lambda: len(left) > start + 8)
        assert all(abs(m.joint_pos[0] - .1) < .001 and abs(m.joint_pos[1]) < .001 for m in left[start:])
    finally:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=8)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
            raise
        finally:
            node.destroy_node()
            rclpy.shutdown()
    assert child.returncode == 0


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as directory:
        run(sys.argv[1], Path(directory))
