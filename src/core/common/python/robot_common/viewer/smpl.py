"""Render the neutral SMPL-H mesh with native PICO bone transforms."""
from __future__ import annotations

import argparse
from collections import deque
import json
import hashlib
from pathlib import Path
import select
import socket
import time

import numpy as np
import viser
import zmq


def rigid_hand_weights(weights: np.ndarray) -> np.ndarray:
    """Merge neutral finger transforms into wrists, preserving Viser's top-4 skinning."""
    indices = np.argsort(weights, axis=1)[:, -4:]
    selected = np.zeros_like(weights)
    np.put_along_axis(selected, indices, np.take_along_axis(weights, indices, axis=1), axis=1)
    selected[:, 20] += selected[:, 22:37].sum(axis=1)
    selected[:, 21] += selected[:, 37:52].sum(axis=1)
    return selected[:, :22]


def serve(control: socket.socket, config: dict) -> None:
    mesh_path = Path(config["mesh_path"])
    if hashlib.sha256(mesh_path.read_bytes()).hexdigest() != config["mesh_sha256"]:
        raise ValueError("SMPL-H viewer mesh checksum mismatch")
    with np.load(mesh_path, allow_pickle=False) as data:
        vertices = data["vertices"].copy()
        faces = data["faces"].copy()
        weights = data["weights"].copy()
        rest = data["joints"].copy()
    if not np.array_equal(rest, np.asarray(config["rest_joints"], dtype=np.float32)):
        raise ValueError("SMPL-H mesh and native rest skeleton differ")
    server = viser.ViserServer(host="127.0.0.1", port=config["port"], label="PICO SMPL")
    context = zmq.Context()
    frames = context.socket(zmq.PULL)
    frames.setsockopt(zmq.LINGER, 0)
    frames.setsockopt(zmq.CONFLATE, 1)
    try:
        if server.get_port() != config["port"]:
            raise RuntimeError(f"SMPL viewer port {config['port']} is unavailable")
        frames.connect(config["endpoint"])
        server.scene.set_up_direction("+z")
        server.scene.add_grid("/ground", width=6, height=6, plane="xy")
        timing = server.gui.add_markdown("等待 PICO 输入…")
        with server.gui.add_folder("诊断详情", expand_by_default=False):
            details = server.gui.add_markdown("暂无数据")
        # Fingers stay neutral, so their skin transforms equal the wrist's.
        # Keep the same mesh deformation with 22 animated bones instead of 52.
        weights = rigid_hand_weights(weights)
        bind_wxyz = np.zeros((22, 4), dtype=np.float32)
        bind_wxyz[:, 0] = 1
        mesh = server.scene.add_mesh_skinned(
            "/smpl/mesh", vertices=vertices, faces=faces,
            bone_wxyzs=bind_wxyz, bone_positions=rest[:22], skin_weights=weights,
            color=(120, 190, 255), side="double", material="standard", flat_shading=False,
            wxyz=(2**-.5, 2**-.5, 0.0, 0.0),
            position=(0.0, 0.0, -float(vertices[:, 1].min())), visible=False)

        @server.on_client_connect
        def connected(client):
            client.camera.position = (1.8, -2.8, 1.4)
            client.camera.look_at = (0.0, 0.0, 0.9)

        control.sendall(b"ready")
        last_frame = None
        arrivals = deque()
        stream = None
        next_timing = 0.0
        input_timing = {}
        conversion_timing = {}
        previous_count = 0
        skipped = 0
        interval_ms = 0.0
        stale = False
        while True:
            if select.select([control], [], [], 0)[0] and control.recv(1024) in (b"", b"stop"):
                break
            if frames.poll(33, zmq.POLLIN):
                payload = frames.recv_json()
                now = time.monotonic()
                positions = np.asarray(payload["bone_positions"], dtype=np.float32)
                rotations = np.asarray(payload["bone_wxyz"], dtype=np.float32)
                if (positions.shape != (52, 3) or rotations.shape != (52, 4) or
                        not np.isfinite(positions).all() or not np.isfinite(rotations).all()):
                    continue
                with server.atomic():
                    for j, bone in enumerate(mesh.bones):
                        bone.wxyz = rotations[j]
                        bone.position = positions[j]
                    mesh.visible = True
                if stream != payload["stream_id"]:
                    arrivals.clear()
                    last_frame = None
                    stream = payload["stream_id"]
                    previous_count = 0
                    skipped = 0
                interval_ms = 0 if last_frame is None else (now - last_frame)*1000
                arrivals.append((now, interval_ms))
                last_frame = now
                input_timing = payload.get("input_timing", {})
                conversion_timing = payload.get("conversion_timing", {})
                count = int(conversion_timing.get("count", 0))
                skipped += max(0, count - previous_count - 1)
                previous_count = count
                stale = False
            elif last_frame is not None and time.monotonic() - last_frame > 0.5 and not stale:
                stale = True
            now = time.monotonic()
            if last_frame is not None and now >= next_timing:
                next_timing = now + .5
                while arrivals and now - arrivals[0][0] > 5:
                    arrivals.popleft()
                recent = [stamp for stamp, _ in arrivals if now - stamp <= 1]
                fps = (len(recent)-1)/(recent[-1]-recent[0]) if len(recent)>1 else 0.0
                max_gap = max((gap for _, gap in arrivals), default=0)
                age_ms = (now - last_frame)*1000
                timing.content = (
                    "PICO 输入已中断，保留最后一帧。" if stale else
                    f"输入 **{input_timing.get('fps', 0):.0f} FPS** · 显示 **{fps:.0f} FPS**\n\n"
                    f"近 5 秒最大间隔：输入 {input_timing.get('max_interval_ms', 0):.0f} ms / 显示 {max_gap:.0f} ms")
                details.content = (
                    f"**ROS 接收：{0 if stale else input_timing.get('fps', 0):.1f} FPS** · "
                    f"间隔 {input_timing.get('interval_ms', 0):.1f} ms · "
                    f"近 5 秒最大 {input_timing.get('max_interval_ms', 0):.1f} ms\n\n"
                    f"**SMPL 转换：{0 if stale else conversion_timing.get('fps', 0):.1f} FPS** · "
                    f"单帧 {conversion_timing.get('duration_ms', 0):.2f} ms\n\n"
                    f"**Viewer 取帧：{0 if stale else fps:.1f} FPS** · "
                    f"间隔 {interval_ms:.1f} ms · 近 5 秒最大 {max_gap:.1f} ms\n\n"
                    f"显示端跳过已转换帧：{skipped} · 距末帧 {age_ms:.0f} ms")
    finally:
        frames.close(0)
        context.term()
        server.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fd", type=int, required=True)
    args = parser.parse_args()
    with socket.socket(fileno=args.fd) as control:
        try:
            serve(control, json.loads(control.recv(65536)))
        except Exception as exc:
            try:
                control.send(("error:" + str(exc)).encode()[:2048], socket.MSG_DONTWAIT)
            except OSError:
                pass
            raise


if __name__ == "__main__":
    main()
