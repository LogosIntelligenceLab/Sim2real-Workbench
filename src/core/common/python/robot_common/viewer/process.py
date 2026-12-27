"""Shared Reference Motion Viewer worker, adapted from the existing Python renderer IPC.

Only display snapshots and Viewer control events cross this local channel. The worker
does not subscribe to ROS, solve IK, or send robot commands.
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import select
import socket
import threading
import time
from types import SimpleNamespace

import zmq

from .viewer import LiveReferenceMjviser


class DeadlineRateLimiter:
    def __init__(self, frequency: float) -> None:
        if not math.isfinite(frequency) or frequency <= 0:
            raise ValueError("publish_hz must be finite and positive")
        self.period = 1.0 / frequency
        self.next_tick = time.perf_counter() + self.period

    def sleep(self) -> None:
        remaining = self.next_tick - time.perf_counter()
        if remaining > 0:
            time.sleep(remaining)
        now = time.perf_counter()
        missed = max(0, math.floor((now - self.next_tick) / self.period))
        self.next_tick += (missed + 1) * self.period


def serve(control: socket.socket, config: dict, viewer_factory=LiveReferenceMjviser) -> None:
    reset = threading.Event()
    ground = threading.Event()
    commands = deque()
    context = zmq.Context()
    frames = context.socket(zmq.PULL)
    frames.setsockopt(zmq.LINGER, 0)
    frames.setsockopt(zmq.CONFLATE, 1)
    viewer = None
    try:
        frames.connect(config["endpoint"])
        viewer = viewer_factory(
            SimpleNamespace(viewer_track_body_names=config["viewer_track_body_names"]),
            show_xrobot_frames=config["show_xrobot_frames"],
            on_reset=reset.set,
            on_ground=ground.set,
            mjcf_path=config["mjcf_path"],
            port=config["port"],
            source=config.get("source", "Retarget"),
            automatic_height=config.get("automatic_height", True),
            inference_controls=config.get("inference_controls"),
            on_command=lambda value: commands.append(json.dumps(value, ensure_ascii=False).encode()),
        )
        if viewer.viewer.server.get_port() != config["port"]:
            raise RuntimeError(f"Viewer port {config['port']} is unavailable")
        rate = DeadlineRateLimiter(config["publish_hz"])
        control.sendall(b"ready")
        control.setblocking(False)
        while True:
            if select.select([control], [], [], 0)[0]:
                if control.recv(1024) in (b"", b"stop"):
                    break
            for command, event in ((b"reset", reset), (b"ground", ground)):
                if event.is_set():
                    try:
                        control.send(command)
                        event.clear()
                    except BlockingIOError:
                        pass
            if commands:
                try:
                    control.send(commands[0])
                    commands.popleft()
                except BlockingIOError:
                    pass
            if frames.poll(20, zmq.POLLIN):
                viewer.render_payload(frames.recv_json())
            else:
                viewer.render_idle()
            rate.sleep()
    finally:
        if viewer is not None:
            viewer.close()
        frames.close(0)
        context.term()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fd", type=int, required=True)
    args = parser.parse_args()
    with socket.socket(fileno=args.fd) as control:
        try:
            config = json.loads(control.recv(65536))
            serve(control, config)
        except Exception as exc:
            try:
                control.send(("error:" + str(exc)).encode()[:65536], socket.MSG_DONTWAIT)
            except OSError:
                pass
            raise


if __name__ == "__main__":
    main()
