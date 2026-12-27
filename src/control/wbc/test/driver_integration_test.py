"""Offline demo_bot loopback: mode changes, two-axis ROS telemetry and synthetic TTS."""
from copy import deepcopy
import json
import os
import sys
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "scripts/test"))
from voice_fixture import voice_fixture

os.environ.update(ROS_DOMAIN_ID="192", ROS_LOCALHOST_ONLY="1", SIM2REAL_ROBOT_INTERFACE="lo",
                  SIM2REAL_ROBOT="demo_bot", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp")
for key in ("CYCLONEDDS_URI", "SIM2REAL_SIM_PRESET", "ROS_NAMESPACE"):
    os.environ.pop(key, None)

import rclpy
from ament_index_python.packages import get_package_prefix
from ament_index_python.resources import get_resource
from robot_interfaces.msg import EndEffectorReference, HandCommand, RobotReference, RobotAction, RobotState
from std_msgs.msg import String


def main(config=None, hand_service=None):
    with_hand = hand_service is not None
    prefix = Path(get_package_prefix("demo_bot"))
    for kind, key in (("robot_bodies", "demo_bot"), ("robot_wbc_drivers", "demo_loopback")):
        if Path(get_resource(kind, key)[1]) != prefix:
            raise RuntimeError("Load only the bundled demo_bot overlay for this test")
    binary = Path(get_package_prefix("robot_wbc")) / "lib/robot_wbc/wbc_node"
    asset = "demo_bot_two_axis" if with_hand else "demo_bot_2dof"
    args = [binary, "--robot-io", "inline", "--config", config or prefix / "share/demo_bot/wbc.yaml",
            "--robot-interface", "lo", "--operator-source", "web"]
    args += ["--hand", "two_axis"] if with_hand else ["--motion-ros-asset", asset]
    check = [*args, "--check-live", "--json"]
    info = json.loads(subprocess.check_output(check, env=dict(os.environ, SIM2REAL_SIM_PRESET="0")))
    blocked = subprocess.run(check, env=dict(os.environ, SIM2REAL_SIM_PRESET="1"),
                             capture_output=True, text=True, timeout=10)
    assert blocked.returncode and json.loads(blocked.stdout)["issues"][0]["code"] == "incompatible"
    if not (info["robot"] == "demo_bot" and info["driver"] == "demo_loopback" and
            info["hardware"] and not info["unitree"] and not info["simulation_only"]):
        raise RuntimeError("Demo adapter unavailable")
    bad = subprocess.run([*args, "--motion-ros-asset", "g1_29dof", "--check"],
                         capture_output=True, timeout=10)
    assert bad.returncode != 0
    if with_hand:
        for conflict in (["--motion-ros-asset", "demo_bot_2dof"], ["--body-only"], ["--hand", "none"]):
            bad = subprocess.run([*args, *conflict, "--check"], capture_output=True, timeout=10)
            assert bad.returncode, conflict
    rclpy.init()
    node = rclpy.create_node("demo_driver_check")
    status, actions, states, hand_targets = {}, [], [], []
    node.create_subscription(HandCommand, "/hand/left/command", hand_targets.append, 16)
    node.create_subscription(String, "/control/mode_status", lambda m: status.update(json.loads(m.data)), 16)
    node.create_subscription(RobotState, "/robot/state", states.append, 64)
    node.create_subscription(RobotAction, "/robot/action", actions.append, 64)
    commands = node.create_publisher(String, "/control/command", 8)
    reference = node.create_publisher(RobotReference, "/robot/reference", 8)
    frame = RobotReference(schema_version=2, asset=asset, stream_id=str(uuid.uuid4()),
                           joint_pos=[.25, -.125], root_quat_wxyz=[1., 0., 0., 0.])
    if with_hand:
        frame.hands = [EndEffectorReference(name="left_hand", joint_names=["bend", "spread"],
                                            joint_pos=[.5, -.25], valid=True)]
    with tempfile.TemporaryDirectory() as directory, voice_fixture(directory, "demo_bot", "demo_bot/demo_voice") as (env, spoken):
        log = Path(directory) / "wbc.log"
        with log.open("w") as sink:
            child = subprocess.Popen(args, env=env, stdout=sink, stderr=subprocess.STDOUT)

        def wait(check, feed=False, duplicate=False):
            deadline = time.monotonic() + 12
            last = 0
            while time.monotonic() < deadline:
                if child.poll() is not None:
                    raise RuntimeError(log.read_text())
                if feed and time.monotonic_ns() - last > 20_000_000:
                    last = time.monotonic_ns()
                    frame.sequence += 1
                    frame.sample_timestamp_ns = time.time_ns()
                    for hand in frame.hands:
                        hand.sample_timestamp_ns = frame.sample_timestamp_ns
                    reference.publish(frame)
                    if duplicate:
                        # New timestamp but the same sequence. The body rejects
                        # this frame, so its valid-looking hand must be ignored too.
                        stale = deepcopy(frame)
                        stale.sample_timestamp_ns += 1
                        stale.hands[0].sample_timestamp_ns = stale.sample_timestamp_ns
                        stale.hands[0].joint_pos = [.125, .375]
                        reference.publish(stale)
                rclpy.spin_once(node, timeout_sec=.01)
                if check():
                    return
            raise TimeoutError((status, log.read_text()))

        def change(target, feed=False):
            assert commands.get_subscription_count() == 1
            request = dict(request_id=str(uuid.uuid4()), state=target, stream_id=status["stream_id"],
                           expected_state=status["state"], expires_ns=time.time_ns() + 800_000_000)
            commands.publish(String(data=json.dumps(request)))
            wait(lambda: status.get("result", {}).get("request_id") == request["request_id"], feed)
            return status["result"]["ok"]

        try:
            wait(lambda: status.get("state") == "passive" and len(states) >= 6 and len(actions) >= 6
                 and commands.get_subscription_count() == 1)
            assert change("fixstand")
            wait(lambda: status["stand_complete"])
            if with_hand:
                wait(lambda: len(hand_targets) > 1)
                assert all(list(m.joint_pos) == [0., 0.] for m in hand_targets)
            else:
                assert not hand_targets and node.count_publishers("/hand/left/command") == 0
            assert node.count_publishers("/hand/right/command") == 0
            assert not change("track"), "Tracking without a published reference must be rejected"
            count = len(states)
            wait(lambda: len(states) > count + 12, True)
            assert change("track", True)
            wait(lambda: states[-1].joint_pos[0] > .03 and states[-1].joint_pos[1] < -.015, True)
            assert any(list(m.q_target) == [.25, -.125] for m in actions)
            if with_hand:
                wait(lambda: any(list(m.joint_pos) == [.375, -.25] for m in hand_targets), True)
                start = len(hand_targets)
                wait(lambda: len(hand_targets) >= start + 20, feed=True, duplicate=True)
                assert all(list(m.joint_pos) == [.375, -.25] for m in hand_targets[start:])
                for names, values in ((["spread", "bend"], [.125, .375]),
                                      (["bend", "spread"], [.125, -.75]),
                                      (["bend", "spread"], [.125])):
                    frame.hands[0].joint_names = names
                    frame.hands[0].joint_pos = values
                    start = len(hand_targets)
                    wait(lambda: len(hand_targets) >= start + 15, True)
                    assert all(list(m.joint_pos) == [.375, -.25] for m in hand_targets[start:])
                assert all(m.joint_names == ["bend", "spread"] for m in hand_targets)
            if config is not None and not with_hand:
                wait(lambda: status.get("state") == "passive")
            else:
                assert change("passive")
            if with_hand:
                hand_service.terminate()
                hand_service.wait(timeout=5)
                wait(lambda: "Hand output suspended" in log.read_text())
                baseline = len(states)
                wait(lambda: len(states) > baseline + 20)
                count = len(hand_targets)
                wait(lambda: len(states) > baseline + 60)
                assert len(hand_targets) == count
            assert all(m.robot == "demo_bot" and list(m.joint_names) == ["hip_joint", "knee_joint"]
                       for m in states + actions)
            assert all(b.sequence > a.sequence and b.source_tick > a.source_tick and
                       b.source_monotonic_ns > a.source_monotonic_ns for a, b in zip(states, states[1:]))
            assert all(m.source_kind == "robot" and not m.sim_time_valid for m in states)
            wait(lambda: "进入遥操作模式" in spoken.read_text())
            print(asset, "loopback passed, voice, mode guards,", len(states), "states,", len(actions), "actions,",
                  len(hand_targets), "hand targets")
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=6)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
                raise
            node.destroy_node()
            rclpy.shutdown()
        assert child.returncode == 0, log.read_text()


if __name__ == "__main__":
    main()
    binary = Path(get_package_prefix("robot_hand")) / "lib/robot_hand/hand_node"
    with tempfile.TemporaryDirectory() as work:
        path = Path(work) / "left.yaml"
        path.write_text("""robot: demo_bot
hand_id: two_axis
name: left_hand
namespace: ""
driver: two_axis
driver_config: {label: bench}
rate_hz: 100
command_timeout_s: 0.3
position_limits_rad: {bend: [0, 0.375]}
""")
        service = subprocess.Popen([binary, "--config", path], env=dict(os.environ, XDG_RUNTIME_DIR=work))
        try:
            main(hand_service=service)
        finally:
            if service.poll() is None:
                service.terminate()
                service.wait(timeout=5)
