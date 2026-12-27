"""Viser display and GUI for the native simulator. Physics and robot I/O stay in C++."""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import queue
import select
import socket
import time

import mujoco
import zmq

from .mjviser_viewer import MjviserMujocoViewer


async def sync_viewer(viewer: MjviserMujocoViewer) -> None:
    viewer.sync()


def reset_blocked(state_path: str | None) -> bool:
    """Follow the recorder belonging to this Workbench simulator only."""
    if not state_path:
        return False
    try:
        with open(state_path, encoding="utf-8") as stream:
            state = json.load(stream)
    except FileNotFoundError:
        return False  # No recorder has been started in this workspace.
    except (OSError, ValueError):
        return True
    return (state.get("status") in ("starting", "running", "stopping")
            and state.get("collection_status", {}).get("state") != "idle")


def serve(control: socket.socket, config: dict) -> None:
    model = mujoco.MjModel.from_xml_path(config["model"])
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    tracked = next(
        (body for name in (config.get("root_body", "pelvis"), "torso_link")
         if (body := mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)) >= 0),
        None,
    )
    viewer = MjviserMujocoViewer(
        model, data, label="Sim2Real Simulator", port=config["port"],
        tracked_body_id=tracked,
    )
    context = zmq.Context()
    frames = context.socket(zmq.PULL)
    frames.setsockopt(zmq.LINGER, 0)
    frames.setsockopt(zmq.CONFLATE, 1)
    frames.connect(config["endpoint"])
    try:
        if viewer.server.get_port() != config["port"]:
            raise RuntimeError(f"Viser port {config['port']} is unavailable")
        gui = viewer.server.gui
        state_path = os.getenv("SIM2REAL_SIM_COLLECTION_STATE")
        reset_button = gui.add_button("Reset sim", disabled=reset_blocked(state_path))
        next_check = 0.0
        gui.add_markdown(f"Scene: `{config['scene']}` — Reset restores the fixed layout.")
        with gui.add_folder("Elastic Band"):
            enabled = gui.add_checkbox("Enabled", initial_value=True)
            length = gui.add_slider("Length", min=0.0, max=2.0, step=0.05,
                                    initial_value=0.6)
        reset_timestamp = float(reset_button.update_timestamp)
        last_band = (True, 0.6)
        pending_band = None
        band_updates = queue.SimpleQueue()

        async def band_changed(event):
            # Server-side snapshot updates also invoke Viser callbacks.
            if event.client_id is not None:
                band_updates.put((event.target is enabled, event.target.value))

        enabled.on_update(band_changed)
        length.on_update(band_changed)
        control.sendall(b"ready")
        control.setblocking(False)
        while True:
            if select.select([control], [], [], 0)[0]:
                if control.recv(1024) in (b"", b"stop"):
                    break
            timestamp = float(reset_button.update_timestamp)
            # Recheck on click too, including clicks queued before a state update.
            clicked = timestamp != reset_timestamp
            now = time.monotonic()
            if state_path and (clicked or now >= next_check):
                blocked = reset_blocked(state_path)
                if reset_button.disabled != blocked:
                    reset_button.disabled = blocked
                next_check = now + 0.25
            if clicked:
                reset_timestamp = timestamp
                if not reset_button.disabled:
                    control.send(b"reset")
            payload = None
            if frames.poll(20, zmq.POLLIN):
                payload = frames.recv_json()
            # Capture user events independently of the displayed value: an older
            # physics frame must not erase a click received while waiting above.
            band = list(pending_band if pending_band is not None else last_band)
            changed = False
            while True:
                try:
                    is_enabled, value = band_updates.get_nowait()
                except queue.Empty:
                    break
                band[0 if is_enabled else 1] = value
                changed = True
            if changed:
                pending_band = (bool(band[0]), float(band[1]))
                control.send(f"elastic:{int(band[0])}:{band[1]:.2f}".encode())
            if payload is not None:
                if "elastic_band" in payload:
                    state = payload["elastic_band"]
                    received_band = (bool(state["enabled"]), float(state["length"]))
                    # Keep the user's choice until C++ confirms it. Frames
                    # already queued before the request are not confirmations.
                    if pending_band is None or received_band == pending_band:
                        last_band = received_band
                        pending_band = None
                        if enabled.value != last_band[0]:
                            enabled.value = last_band[0]
                        if length.value != last_band[1]:
                            length.value = last_band[1]
                if len(payload["qpos"]) != model.nq or len(payload["qvel"]) != model.nv or len(payload["ctrl"]) != model.nu:
                    raise RuntimeError("C++ and Viser MuJoCo model sizes differ")
                data.qpos[:] = payload["qpos"]
                data.qvel[:] = payload["qvel"]
                data.ctrl[:] = payload["ctrl"]
                mujoco.mj_forward(model, data)
                if viewer.has_clients():
                    loop = viewer.server._websock_server.get_message_buffer().event_loop
                    asyncio.run_coroutine_threadsafe(sync_viewer(viewer), loop).result(timeout=5)
    finally:
        frames.close(0)
        context.term()
        viewer.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fd", type=int, required=True)
    args = parser.parse_args()
    with socket.socket(fileno=args.fd) as control:
        try:
            serve(control, json.loads(control.recv(65536)))
        except Exception as exc:
            try:
                control.send(("error:" + str(exc)).encode()[:65536], socket.MSG_DONTWAIT)
            except OSError:
                pass
            raise


if __name__ == "__main__":
    main()
