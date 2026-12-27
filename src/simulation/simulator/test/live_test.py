"""Run the installed C++ simulator in an isolated ROS domain and exercise its wire APIs."""

import os
os.environ["ROS_DOMAIN_ID"] = "201"
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import json
import signal
import socket
import struct
import subprocess
import sys
import time
from urllib.request import Request, urlopen

import rclpy
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import HandState, RobotState
from sensor_msgs.msg import CompressedImage
import zmq


def free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def main(binary: str) -> None:
    state_port, command_port, viewer_port, control_port = (free_port() for _ in range(4))
    assert len({state_port, command_port, viewer_port, control_port}) == 4
    context = zmq.Context()
    state = context.socket(zmq.SUB)
    state.setsockopt(zmq.SUBSCRIBE, b"")
    state.setsockopt(zmq.RCVTIMEO, 5000)
    state.connect(f"tcp://127.0.0.1:{state_port}")
    command = context.socket(zmq.PUB)
    command.bind(f"tcp://127.0.0.1:{command_port}")
    process = subprocess.Popen([binary, "--scene", "empty", "--state-port", str(state_port),
                                "--command-port", str(command_port), "--viewer-port", str(viewer_port),
                                "--control-port", str(control_port)],
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node("simulator_live_test")
    robots, hands, images = [], [], []
    node.create_subscription(RobotState, "/sim/robot/state", robots.append, 10)
    node.create_subscription(HandState, "/sim/hand/left/state", hands.append, 10)
    node.create_subscription(CompressedImage, "/sim/camera/head_rgb/image_raw/compressed",
                             images.append, qos_profile_sensor_data)
    try:
        # Loading both the MuJoCo meshes and the display child can exceed 12 s
        # while other simulation workflows are running on the same machine.
        deadline = time.monotonic() + 30
        page = ""
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise AssertionError("simulator exited during startup")
            rclpy.spin_once(node, timeout_sec=.1)
            try:
                with urlopen(f"http://127.0.0.1:{viewer_port}/", timeout=.5) as response:
                    page = response.read().decode()
            except OSError:
                pass
            if robots and hands and images and "viser" in page.lower():
                break
        else:
            raise AssertionError("simulator streams did not become ready")
        assert robots[-1].source_kind == "simulator" and robots[-1].sim_time_valid
        assert len(robots[-1].joint_names) == 29
        assert hands[-1].source_kind == "simulator" and len(hands[-1].joint_pos) == 6
        assert bytes(images[-1].data).startswith(b"\xff\xd8")
        assert "viser" in page.lower() and "frame.jpg" not in page
        with urlopen(f"http://127.0.0.1:{control_port}/elastic.json", timeout=2) as response:
            assert json.load(response) == {"enabled": True, "length": 0.6}
        toggle = Request(f"http://127.0.0.1:{control_port}/elastic?enabled=0&length=0.8",
                         method="POST", data=b"")
        with urlopen(toggle, timeout=2) as response:
            assert json.load(response) == {"enabled": False, "length": 0.8}
        with urlopen(f"http://127.0.0.1:{control_port}/elastic.json", timeout=2) as response:
            assert json.load(response) == {"enabled": False, "length": 0.8}
        toggle = Request(f"http://127.0.0.1:{control_port}/elastic?enabled=1&length=0.6",
                         method="POST", data=b"")
        with urlopen(toggle, timeout=2) as response:
            assert json.load(response)["enabled"] is True
        packet = state.recv()
        count, tick, has_torque = struct.unpack_from("<III", packet)
        assert (count, has_torque) == (29, 1) and tick >= 0
        assert len(packet) == 12 + (4 + 3 + 3 * 29) * 4
        old_stream = robots[-1].stream_id
        request = Request(f"http://127.0.0.1:{control_port}/reset?request_id=live-test-1",
                          method="POST", data=b"")
        with urlopen(request, timeout=6) as response:
            reset = json.load(response)
        assert reset["reset_count"] == 1
        with urlopen(request, timeout=6) as response:
            assert json.load(response)["reset_count"] == 1
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and robots[-1].stream_id == old_stream:
            rclpy.spin_once(node, timeout_sec=.1)
        assert robots[-1].stream_id != old_stream
        # Pause just this test's simulator. Real-time physics must discard
        # the missed deadlines instead of racing through them on resume.
        process.send_signal(signal.SIGSTOP)
        try:
            time.sleep(.4)
        finally:
            resumed = time.monotonic_ns()
            process.send_signal(signal.SIGCONT)
        deadline = time.monotonic() + 5
        while robots[-1].source_monotonic_ns < resumed + 200_000_000:
            assert time.monotonic() < deadline, "Simulator did not resume"
            rclpy.spin_once(node, timeout_sec=.05)
        first = next(s for s in robots if s.source_monotonic_ns >= resumed)
        last = robots[-1]
        elapsed = last.source_monotonic_ns - first.source_monotonic_ns
        simulated = last.sim_time_ns - first.sim_time_ns
        assert 0 < simulated <= elapsed + 40_000_000, (simulated, elapsed)
        print("C++ simulator live ROS, ZMQ, Viser, JPEG, Reset and stall recovery passed")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        try:
            output, _ = process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
        if sys.exc_info()[0] is not None:
            print(output, file=sys.stderr)
        state.close(0)
        command.close(0)
        context.term()


if __name__ == "__main__":
    main(sys.argv[1])
