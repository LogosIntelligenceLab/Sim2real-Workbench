#!/usr/bin/env python3
"""Verify that the PICO TCP protocol delivers current JPEG frames from configured streams."""

import argparse
import json
import os
import socket
import struct
import sys
import time
from pathlib import Path
from urllib.request import urlopen

import yaml


def read_exact(connection: socket.socket, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        chunk = connection.recv(size - len(data))
        if not chunk:
            raise RuntimeError(f"video connection ended after {len(data)}/{size} bytes")
        data.extend(chunk)
    return bytes(data)


def receive(connection: socket.socket) -> tuple[int, bytes]:
    header = read_exact(connection, 5)
    size = struct.unpack("!I", header[1:])[0]
    if not 0 < size <= 16 * 1024 * 1024:
        raise RuntimeError(f"invalid video packet length: {size}")
    return header[0], read_exact(connection, size)


def send_status(connection: socket.socket, status: dict) -> None:
    body = json.dumps(status).encode()
    connection.sendall(bytes([3]) + struct.pack("!I", len(body)) + body)


def health(port: int) -> dict:
    with urlopen(f"http://127.0.0.1:{port}/health", timeout=3) as response:
        return json.load(response)


def check(camera_id: str, state: dict, host: str, port: int, control: int) -> None:
    first = state["cameras"][camera_id]
    if first["clients"]:
        time.sleep(2)
        last = health(control)["cameras"][camera_id]
        if not last["clients"] or last["error"] or last["sent"] <= first["sent"] or last["topic"] != first["topic"]:
            raise RuntimeError(f"active stream {camera_id} stalled or changed: {last}")
        print(f"{camera_id}: {last['sent'] - first['sent']} JPEG frames sent in 2 s")
        return
    with socket.create_connection((host, port), timeout=7) as connection:
        connection.settimeout(7)
        send_status(connection, {"protocol": 2, "codec": "jpeg", "camera_id": camera_id})
        kind, body = receive(connection)
        if kind != 1:
            raise RuntimeError(f"expected video configuration, received packet {kind}")
        config = json.loads(body)
        if (config["camera_id"] != camera_id or config["source"] != first["topic"]
                or config["layout"] != first["layout"] or config["view"] != first["view"]
                or set(config["available_cameras"]) != set(state["available_cameras"]) | {camera_id}):
            raise RuntimeError(f"unexpected video configuration: {config}")
        send_status(connection, {"session": config["session"], "ready": True})
        for _ in range(3):
            kind, image = receive(connection)
            if kind != 2 or not image.startswith(b"\xff\xd8") or not image.endswith(b"\xff\xd9"):
                raise RuntimeError("video sender did not deliver a complete JPEG")
        print(f"{camera_id}: {config['width']}x{config['height']}, 3 JPEG frames from {config['source']}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parents[5] / "configs/local" / os.environ.get("SIM2REAL_ROBOT", "g1") / "video/pico-video.yaml")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--camera-id")
    group.add_argument("--all", action="store_true")
    args = parser.parse_args()
    try:
        config = yaml.safe_load(args.config.read_text())
        host = config.get("host", "0.0.0.0")
        if host == "0.0.0.0":
            host = "127.0.0.1"
        control = config.get("control_port", 13581)
        state = health(control)
        ids = list(state["cameras"]) if args.all else [args.camera_id or state["default_camera"]]
        for camera_id in ids:
            check(camera_id, health(control), host, config.get("port", 13579), control)
        return 0
    except (OSError, RuntimeError, KeyError, ValueError, yaml.YAMLError) as error:
        print(f"PICO video protocol check failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
