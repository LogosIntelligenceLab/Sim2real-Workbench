"""Complete feedback publication and read-only operation, using a fake SDK."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

os.environ.pop("CYCLONEDDS_URI", None)
os.environ.update(ROS_DOMAIN_ID=str(80 + os.getpid() % 100), ROS_LOCALHOST_ONLY="1")
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from robot_interfaces.msg import HandCommand, HandState, HandStatus, HandCapabilities

with tempfile.TemporaryDirectory(prefix="hand-feedback-test-") as directory:
    root = Path(directory)
    config = root / "hand.yaml"
    base = 'robot: g1\nnamespace: ""\nname: left_hand\ndriver: revo2\ndriver_config: {serial: test-left, slave_id: 126, baudrate: 460800, device_glob: /dev/null}\nrate_hz: 0\ncommand_timeout_s: 0.3\n'
    env = dict(os.environ, LD_PRELOAD=str(Path(sys.argv[2]).resolve()),
               XDG_RUNTIME_DIR=str(root), FAKE_HAND_WRITES=str(root / "writes"))
    # Feedback decimation is deliberately not supported: preserve every read.
    config.write_text(base + "publish_rate_hz: 50\n")
    result = subprocess.run([sys.argv[1], "--config", str(config)], env=env,
                            capture_output=True, text=True, timeout=5)
    assert result.returncode != 0 and "invalid hand configuration" in result.stderr
    config.write_text(base.replace("left_hand", "gripper"))
    result = subprocess.run([sys.argv[1], "--config", str(config), "--check-driver"], env=env,
                            capture_output=True, text=True, timeout=5)
    assert result.returncode == 1 and "Revo2 requires" in result.stderr
    for invalid in (base + "control_mode: effort\n", base.replace("driver: revo2\n", ""),
                    base + "side: right\n", base.replace("serial: test-left", "serial: one, serial: two")):
        config.write_text(invalid)
        result = subprocess.run([sys.argv[1], "--config", str(config), "--check-driver"], env=env,
                                capture_output=True, text=True, timeout=5)
        assert result.returncode == 1
    config.write_text(base)
    rclpy.init()
    node = Node("hand_feedback_test")
    states, statuses, capabilities = [], [], []
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(HandStatus, "/hand/left/status", statuses.append, retained)
    node.create_subscription(HandCapabilities, "/hand/left/capabilities", capabilities.append, retained)
    commander = node.create_publisher(HandCommand, "/hand/left/command", 1)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)

    with (root / "node.log").open("w+") as log:
        process = subprocess.Popen([sys.argv[1], "--config", str(config), "--read-only"],
                                   env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            spin(2)
            assert process.poll() is None and statuses[-1].connected
            assert statuses[-1].measured_rate_hz > 200  # Reads continue without a state consumer.
            assert commander.get_subscription_count() == 0 and node.count_subscribers("/hand/left/control") == 0
            assert capabilities[-1].read_only and not capabilities[-1].active_mode
            assert capabilities[-1].stream_id == statuses[-1].stream_id
            subscription = node.create_subscription(HandState, "/hand/left/state", states.append, 16)
            spin(.5)
            states.clear()
            spin(1.2)
            assert 200 <= len(states) <= 500, len(states)
            assert all(b.sequence == a.sequence + 1 for a, b in zip(states, states[1:]))
            assert all(b.source_monotonic_ns > a.source_monotonic_ns for a, b in zip(states, states[1:]))
            assert all(list(m.position_raw) == [200] * 6 for m in states)
            # Even a valid command must have no SDK effect in read-only mode.
            command = HandCommand()
            command.header.stamp = node.get_clock().now().to_msg()
            command.joint_names = states[-1].joint_names
            command.joint_pos = [.5] * 6
            commander.publish(command)
            spin(.1)
            assert not (root / "writes").exists()
            node.destroy_subscription(subscription)
            spin(.5)
            states.clear()
            node.create_subscription(HandState, "/hand/left/state", states.append, 16)
            spin(.3)
            assert states  # Resume immediately with new samples, no retained stale state.
            m = states[-1]
            age = time.time_ns() - (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)
            assert 0 <= age < 100_000_000
            assert statuses[-1].read_errors == 0
            process.send_signal(signal.SIGINT)
            assert process.wait(timeout=5) == 0
            assert not (root / "writes").exists()
            print("Hand feedback: complete >200 Hz feedback publication, late subscribers, read-only, config validation passed")
        except BaseException:
            log.seek(0)
            print(log.read(), file=sys.stderr)
            raise
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            node.destroy_node()
            rclpy.shutdown()
