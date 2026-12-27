"""Exercise native MuJoCo and real ZMQ packets beyond the old receive buffer."""
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time

import zmq


def register(prefix, count):
    marker = prefix / "share/ament_index/resource_index/robot_bodies/wide"
    marker.parent.mkdir(parents=True)
    marker.write_text("wide")
    package = prefix / "share/wide"
    package.mkdir()
    names = [f"axis_{i}" for i in range(count)]
    profile = dict(schema_version=1, robot="wide", vendor="test", asset="wide_body",
                   joints=names, root_body="base", simulation_model="robot.xml")
    (package / "robot.json").write_text(json.dumps(profile))
    links = "".join(f'<body name="link_{name}"><joint name="{name}"/>'
                    '<inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body>' for name in names)
    motors = "".join(f'<motor name="{name}" joint="{name}"/>' for name in names)
    (package / "robot.xml").write_text(
        '<mujoco><worldbody><body name="base" pos="0 0 1">'
        '<freejoint name="floating_base_joint"/><geom type="sphere" size="0.1"/>'
        f'{links}</body></worldbody><actuator>{motors}</actuator></mujoco>')


def free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def run(binary, prefix):
    count = 256
    register(prefix, count)
    env = dict(os.environ, ROS_DOMAIN_ID="176", ROS_LOCALHOST_ONLY="1",
               AMENT_PREFIX_PATH=str(prefix) + os.pathsep + os.environ["AMENT_PREFIX_PATH"])
    env.pop("CYCLONEDDS_URI", None)
    with zmq.Context() as context, context.socket(zmq.PUB) as tx, context.socket(zmq.SUB) as rx:
        command = tx.bind_to_random_port("tcp://127.0.0.1")
        state, viewer, control = free_port(), free_port(), free_port()
        assert len({command, state, viewer, control}) == 4
        rx.setsockopt(zmq.SUBSCRIBE, b"")
        rx.setsockopt(zmq.CONFLATE, 1)
        rx.connect(f"tcp://127.0.0.1:{state}")
        child = subprocess.Popen([binary, "--robot", "wide", "--state-port", str(state),
                                  "--command-port", str(command), "--viewer-port", str(viewer),
                                  "--control-port", str(control), "--duration", "25"], env=env)
        try:
            # Send a torque only to the very last axis. Also try oversized
            # and incomplete messages with a conflicting marker in the data.
            def packet(torque):
                values = [0.] * (5 * count)
                values[3 * count - 1] = torque
                return struct.pack(f"<I{5 * count}fQQ", count, *values, time.monotonic_ns(), 1)

            malformed = packet(-1.)
            assert len(malformed) > 4096
            deadline = time.monotonic() + 20
            received = 0
            while time.monotonic() < deadline:
                assert child.poll() is None
                if received < 30:
                    tx.send(malformed + b"x" if received % 2 else malformed[:-1])
                else:
                    tx.send(packet(1.))
                if not rx.poll(30):
                    continue
                data = rx.recv()
                assert len(data) == 12 + (7 + 3 * count) * 4
                assert struct.unpack_from("<I", data)[0] == count
                torque = struct.unpack_from("<f", data, len(data) - 4)[0]
                assert torque >= 0, "simulator accepted a truncated or oversized command"
                if torque == 1:
                    assert received >= 30
                    break
                received += 1
            else:
                raise AssertionError("last joint of the large command did not reach MuJoCo")
        finally:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
                raise
        assert child.returncode == 0


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        run(sys.argv[1], Path(tmp))
