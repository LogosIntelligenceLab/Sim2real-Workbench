"""Run the production hand node against a fake SDK in an isolated ROS domain."""
import math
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
from robot_interfaces.msg import HandState, HandInfo, HandStatus, HandAction, HandCommand, HandCapabilities

with tempfile.TemporaryDirectory(prefix="hand-native-test-") as directory:
    root = Path(directory)
    config = root/"hand.yaml"
    config.write_text('robot: g1\nnamespace: ""\nname: left_hand\ndriver: revo2\ndriver_config:\n  serial: test-left\n  slave_id: 126\n  baudrate: 460800\n  device_glob: /dev/null\nrate_hz: 0\ncommand_timeout_s: 0.3\n')
    writes = root/"writes"
    disconnect = root/"disconnect"
    env = dict(os.environ, LD_PRELOAD=str(Path(sys.argv[2]).resolve()),
               XDG_RUNTIME_DIR=str(root), FAKE_HAND_WRITES=str(writes),
               FAKE_HAND_DISCONNECT=str(disconnect))
    rclpy.init()
    node = Node("native_hand_test")
    state, info, status, actions = [], [], [], []
    capabilities = []
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for channel, cls, values, qos in [
        ("capabilities", HandCapabilities, capabilities, retained),
        ("state", HandState, state, 16), ("info", HandInfo, info, retained),
        ("status", HandStatus, status, retained), ("action", HandAction, actions, 16)
    ]:
        node.create_subscription(cls, "/hand/left/"+channel, values.append, qos)
    publisher = node.create_publisher(HandCommand, "/hand/left/command", 1)
    with (root/"node.log").open("w+") as log:
        process = subprocess.Popen([sys.argv[1], "--config", str(config), "--hand", "revo2"], env=env,
                                   stdout=log, stderr=subprocess.STDOUT)
        def wait(condition, timeout=5):
            deadline = time.monotonic()+timeout
            while not condition() and time.monotonic()<deadline:
                rclpy.spin_once(node, timeout_sec=.02)
            assert condition(), (len(state), len(info), len(status), len(actions), publisher.get_subscription_count(), node.get_node_names_and_namespaces())
        def send(position):
            m = HandCommand()
            m.header.stamp = node.get_clock().now().to_msg()
            m.joint_names = state[-1].joint_names
            m.joint_pos = [float(position)]*6
            publisher.publish(m)
        def spin_for(seconds, position=None):
            deadline = time.monotonic()+seconds
            next_command = 0
            while time.monotonic()<deadline:
                if position is not None and time.monotonic()>=next_command:
                    send(position)
                    next_command = time.monotonic()+.05
                rclpy.spin_once(node, timeout_sec=.005)
        try:
            wait(lambda: len(state)>3 and info and capabilities and status and publisher.get_subscription_count()==1)
            for channel, depth, durability in (
                ("state", 8, DurabilityPolicy.VOLATILE),
                ("action", 8, DurabilityPolicy.VOLATILE),
                ("info", 1, DurabilityPolicy.TRANSIENT_LOCAL),
                ("status", 1, DurabilityPolicy.TRANSIENT_LOCAL),
            ):
                endpoints = node.get_publishers_info_by_topic("/hand/left/" + channel)
                assert len(endpoints) == 1, (channel, endpoints)
                qos = endpoints[0].qos_profile
                assert qos.depth == depth and qos.reliability == ReliabilityPolicy.RELIABLE
                assert qos.durability == durability, (channel, qos)
            assert not writes.exists() and not actions
            assert info[-1].serial_number=="test-left"
            assert info[-1].sdk_version=="2.0.5"
            cap = capabilities[-1]
            assert (cap.driver, cap.hand_id, cap.side, cap.robot) == ("revo2", "revo2", "left", "g1")
            assert cap.control_modes == ["position"] and cap.active_mode == "position"
            assert cap.stream_id == state[-1].stream_id and not cap.tactile_published
            assert status[-1].connected and status[-1].voltage_valid
            assert state[-1].source_kind=="robot" and state[-1].motor_feedback_valid
            assert list(state[-1].position_raw)==[200]*6
            assert abs(state[-1].joint_pos[0]-.2*math.pi/2)<1e-6
            send(4)
            wait(lambda: status[-1].rejected_commands==1)
            assert not writes.exists() and not actions
            send(.5)
            wait(lambda: any(a.reason=="target" for a in actions))
            target = next(a for a in actions if a.reason=="target")
            assert list(target.position_raw)==[318]*6
            assert target.source_command_timestamp_ns>0 and target.write_monotonic_ns>0
            wait(lambda: any(a.reason=="timeout_hold" for a in actions))
            assert list(actions[-1].position_raw)==[200]*6
            targets = [a for a in actions if a.reason=="target"]
            assert 10<=len(targets)<=16, len(targets)
            assert all(list(a.position_raw)==[318]*6 for a in targets)
            assert len({a.source_command_timestamp_ns for a in targets})==1
            assert all(a.sequence==i for i, a in enumerate(actions))
            count = len(writes.read_text().splitlines())
            assert count==len(actions)
            spin_for(.4)
            assert len(writes.read_text().splitlines())==count
            # Fresh, unchanged ROS targets sustain the SDK stream past the watchdog.
            start = len(actions)
            spin_for(.8, .5)
            sustained = actions[start:]
            assert 30<=len(sustained)<=42, len(sustained)
            assert all(a.reason=="target" and list(a.position_raw)==[318]*6 for a in sustained)
            assert len({a.source_command_timestamp_ns for a in sustained})>=10
            hz = (len(sustained)-1)*1e9/(sustained[-1].write_monotonic_ns-sustained[0].write_monotonic_ns)
            assert 45<=hz<=55, hz
            # Drop the connection while a target is active; it must not be replayed.
            stream = state[-1].stream_id
            disconnect.touch()
            wait(lambda: status[-1].connected is False)
            count = len(writes.read_text().splitlines())
            disconnect.unlink()
            wait(lambda: state[-1].stream_id!=stream and status[-1].connected, timeout=7)
            spin_for(.4)
            assert len(writes.read_text().splitlines())==count
            wait(lambda: capabilities[-1].stream_id == state[-1].stream_id)
            assert info[-1].stream_id==state[-1].stream_id
            send(.6)
            wait(lambda: actions[-1].reason=="target" and actions[-1].stream_id==state[-1].stream_id)
            process.send_signal(signal.SIGINT)
            wait(lambda: actions[-1].reason=="shutdown_hold")
            assert process.wait(timeout=5)==0
            print(f"Native hand ROS/SDK lifecycle passed: {hz:.1f} Hz repeated targets, unchanged-command refresh, no startup/reconnect motion, validation, timeout/shutdown hold")
        except BaseException:
            log.seek(0)
            print(log.read(), file=sys.stderr)
            raise
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            node.destroy_node()
            rclpy.shutdown()
