"""Display-only Reference Motion viewer; no XR input, GMR or ROS publishers."""
from __future__ import annotations

import asyncio
import time
import uuid
from pathlib import Path
from typing import Callable, Protocol

import mujoco
import numpy as np
from mjhub import temp_mjcf_with_floor
from .mjviser_viewer import MjviserMujocoViewer


class RobotCfg(Protocol):
    viewer_track_body_names: list[str]

    def resolve_mjcf_path(self) -> Path: ...

# Canonical motion payload keys. Avoid importing the robot registry in this child.
XROBOT_BODY_NAMES_KEY = "xrobot_body_names"
XROBOT_BODY_POS_W_KEY = "xrobot_body_pos_w"
XROBOT_BODY_QUAT_W_KEY = "xrobot_body_quat_w"


def reference_qpos(model: mujoco.MjModel, payload: dict):
    """Map named body references for display without changing joint order on ROS."""
    if "qpos" in payload:
        return payload["qpos"]
    if "joint_names" not in payload:
        return None
    names, joints = payload["joint_names"], payload["joint_pos"]
    if len(names) != len(joints) or len(set(names)) != len(names):
        raise ValueError("Invalid reference joint names/positions")
    qpos = model.qpos0.copy()
    qpos[:3] = payload["root_pos_w"]
    qpos[3:7] = payload["root_quat_wxyz"]
    for name, value in zip(names, joints):
        joint = model.joint(name)
        if model.jnt_type[joint.id] not in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE):
            raise ValueError("Reference joint must have one position")
        qpos[joint.qposadr[0]] = value
    fingers = payload.get("finger_positions", {})
    if fingers:
        driven = set()
        for name, value in fingers.items():
            joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id >= 0 and model.jnt_type[joint_id] == mujoco.mjtJoint.mjJNT_HINGE:
                qpos[model.jnt_qposadr[joint_id]] = value
                driven.add(joint_id)
        # Forward kinematics alone does not enforce the distal finger couplings.
        for i in range(model.neq):
            parent = model.eq_obj2id[i]
            if model.eq_type[i] == mujoco.mjtEq.mjEQ_JOINT and parent in driven:
                child = model.jnt_qposadr[model.eq_obj1id[i]]
                driver = model.jnt_qposadr[parent]
                qpos[child] = model.qpos0[child] + np.polynomial.polynomial.polyval(
                    qpos[driver] - model.qpos0[driver], model.eq_data[i, :5])
    if not np.isfinite(qpos).all():
        raise ValueError("Nonfinite reference pose")
    return qpos


class LiveReferenceMjviser:
    def __init__(
        self,
        robot_cfg: RobotCfg,
        *,
        show_xrobot_frames: bool,
        on_reset: Callable[[], None],
        on_ground: Callable[[], None],
        mjcf_path: Path | str | None = None,
        port: int = 8081,
        source: str = "Retarget",
        automatic_height: bool = True,
        inference_controls: dict | None = None,
        on_command: Callable[[dict], None] | None = None,
        ) -> None:
        self.source = source
        self._on_command = on_command
        self._inference_panel = None
        self._pending_instruction = None
        self._inference_epoch = -1
        self._inference_stream = ""
        self._reset_button = None
        self.robot_cfg = robot_cfg
        self.show_xrobot_frames = bool(show_xrobot_frames)
        resolved_mjcf_path = Path(mjcf_path) if mjcf_path is not None else robot_cfg.resolve_mjcf_path()
        self.model = mujoco.MjModel.from_xml_path(str(resolved_mjcf_path))
        if mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor") < 0:
            with temp_mjcf_with_floor(resolved_mjcf_path) as viewer_mjcf_path:
                self.model = mujoco.MjModel.from_xml_path(str(viewer_mjcf_path))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self._tracked_body_id = self._resolve_track_body_id()
        self.viewer = MjviserMujocoViewer(
            self.model,
            self.data,
            label="Reference Motion",
            port=port,
            tracked_body_id=self._tracked_body_id,
            camera_tracking=self._tracked_body_id is not None,
            tracking_time_constant_s=0.4,
            create_gui=False,
        )
        # Replace mjviser's grid at the same scene path, retaining a public handle
        # so its height can change without rebuilding the robot geometry.
        floor_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        floor_body_id = int(self.model.geom_bodyid[floor_id])
        floor_body_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, floor_body_id)
        floor_body_name = floor_body_name or f"body_{floor_body_id}"
        self._floor_id = floor_id
        self._floor = self.viewer.server.scene.add_grid(
            f"/fixed_bodies/{floor_body_name}/floor",
            infinite_grid=True, fade_distance=50.0, shadow_opacity=0.2, plane_opacity=0.4,
        )
        self._fps_panel = self.viewer.server.gui.add_markdown(f"**Reference Motion · {self.source} · — FPS**\n\nWaiting for output")
        self._last_frame_time = None
        self._next_status_update = 0.0
        if inference_controls is not None:
            self._create_inference_controls(inference_controls)
        if inference_controls is None:
            self.viewer.server.gui.add_button("Reset").on_click(lambda _: on_reset())
        if self.source == "Retarget":
            self._calibration_panel = self.viewer.server.gui.add_markdown("Waiting for calibration")
            self.viewer.server.gui.add_button("Calibrate Ground").on_click(lambda _: on_ground())
        if self._tracked_body_id is not None:
            follow = self.viewer.server.gui.add_checkbox(
                "Track Root", initial_value=True,
                hint="Follow the root smoothly on the ground plane.",
            )
            follow.on_update(lambda _: self._set_track_root(bool(follow.value)))
        if self.source == "Retarget":
            with self.viewer.server.gui.add_folder("Details & controls", expand_by_default=False):
                self._details_panel = self.viewer.server.gui.add_markdown("Waiting for calibration")
                ground_help = (
                    "restart ground sampling from the next body frames; resume human input first. "
                    "IK and body-height calibration are preserved." if automatic_height else
                    "Resume human input first, then restart ground sampling."
                )
                reset_help = (
                    "Reset; auto-height samples for 0.5 s. Ground calibration is preserved."
                    if automatic_height else "Reset. Ground calibration is preserved."
                )
                self.viewer.server.gui.add_markdown(
                    "**Both Grips + Y:** recalibrate ground.\n\n"
                    f"**Calibrate Ground:** {ground_help}\n\n"
                    f"**Both Grips + X:** {reset_help}\n\n"
                    "Hold both Grips while releasing X/Y. Exit policy following before Reset.\n\n"
                    "**Left / right stick click:** freeze / resume human input "
                    "(robot retarget mode).\n\n"
                    "FPS measures Retarget output over the last second, not browser rendering."
                )
        self._display_ground_z = 0.0
        self._xrobot_axes = None
        self._latest_payload = None
        self.viewer.server.on_client_connect(self._on_client_connect)

    def _create_inference_controls(self, config: dict) -> None:
        if self._inference_panel is not None or self._on_command is None:
            return
        with self.viewer.server.gui.add_folder("VLA · 文本控制"):
            self._instruction_input = self.viewer.server.gui.add_text(
                "Text prompt", initial_value=config.get("instruction", ""), multiline=True)
            self.viewer.server.gui.add_button("应用指令").on_click(lambda _: self._apply_instruction())
            self.viewer.server.gui.add_button("暂停参考").on_click(
                lambda _: self._on_command({"paused": True}))
            self.viewer.server.gui.add_button("恢复参考").on_click(
                lambda _: self._on_command({"paused": False}))
            self._reset_button = self.viewer.server.gui.add_button("重置推理", disabled=True)
            self._reset_button.on_click(lambda _: self._reset_inference())
            self._inference_panel = self.viewer.server.gui.add_markdown("等待观测和推理状态…")

    def _reset_inference(self) -> None:
        if self._reset_button is None or self._reset_button.disabled or not self._inference_stream:
            return
        self._on_command({"reset_vla": True, "request_id": str(uuid.uuid4()),
                          "stream_id": self._inference_stream,
                          "expires_ns": time.time_ns() + 1_000_000_000})

    def _apply_instruction(self) -> None:
        text = self._instruction_input.value.strip()
        if not text or len(text) > 300:
            self._inference_panel.content = "请输入动作描述，最多 300 个字符。"
            return
        self._pending_instruction = (text, self._inference_epoch)
        self._on_command({"instruction": text})

    def _update_inference_controls(self, payload: dict) -> None:
        if "vla" not in payload:
            return
        self._create_inference_controls(payload)
        if self._inference_panel is None:
            return
        self._inference_epoch = payload.get("epoch", -1)
        self._inference_stream = payload.get("stream_id", "")
        self._reset_button.disabled = not (payload.get("vla_reset_ready") and self._inference_stream)
        instruction = payload.get("instruction", "")
        if self._pending_instruction is not None:
            text, epoch = self._pending_instruction
            if text == instruction and self._inference_epoch > epoch:
                self._pending_instruction = None
        status = payload["vla"]
        state = ("正在重置站姿" if payload.get("vla_reset_in_progress") else "已暂停" if payload.get("paused") else "播放预测" if status.get("playing")
                 else "等待推理" if status.get("in_flight") else "等待观测")
        fps = status.get("fps", 30)
        horizon = status.get("horizon", 30)
        sampling = f"预测 {fps:g} FPS" if fps else "等待服务端采样契约"
        panel = (f"**{state}** · {sampling} / ROS 50 Hz\n\n"
                 f"服务：{payload.get('inference_server', '')}\n\n"
                 f"当前指令：{instruction}\n\n"
                 f"请求 {status.get('requests', 0)} / 完成 {status.get('completed', 0)} · "
                 f"延迟 {status.get('latency_ms', 0):.0f} ms · 帧 {status.get('frame_index', 0) + 1}/{horizon}")
        if status.get("rtc"):
            panel += (f"\n\nRTC · 已排队 {status.get('queued', 0)} 帧 · "
                      f"已承诺前缀 {status.get('delay', 0)} 帧 · 跳过过期目标 {status.get('discarded', 0)} 帧")
        panel += "\n\n重置推理：保持当前 XY/朝向，平滑回到标准站姿并暂停；过渡完成后点击恢复参考开始新一轮。"
        if self._pending_instruction is not None:
            panel += "\n\n新指令已提交，等待参考进程确认。"
        if status.get("error"):
            panel += f"\n\n状态：{status['error']}"
        if self._inference_panel.content != panel:
            self._inference_panel.content = panel

    async def _on_client_connect(self, client) -> None:
        # Viser invokes this callback while holding its client lock. Defer work
        # that calls get_clients() until the callback has returned.
        asyncio.get_running_loop().call_soon(self._on_client_ready, client)

    def _on_client_ready(self, client) -> None:
        clients = self.viewer.server.get_clients()
        if client.client_id not in clients:
            return
        client.camera.fov = np.deg2rad(50.0)
        client.camera.position = (1.41, -2.44, 1.03)
        client.camera.look_at = (
            np.zeros(3) if self.viewer.scene.camera_tracking_enabled
            else self.model.stat.center.copy()
        )
        if self.viewer.scene.camera_tracking_enabled and len(clients) == 1:
            self.viewer.scene.reset_tracking()
        if self._latest_payload is not None:
            self._render_payload(self._latest_payload)

    def _resolve_track_body_id(self) -> int | None:
        for body_name in self.robot_cfg.viewer_track_body_names:
            body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
            if body_id >= 0:
                return int(body_id)
        return None

    def _set_track_root(self, enabled: bool) -> None:
        if self._tracked_body_id is None or self.viewer.scene.camera_tracking_enabled == enabled:
            return
        target = (np.zeros(3) if enabled
                  else np.asarray(self.data.xpos[self._tracked_body_id], dtype=float))
        with self.viewer.server.atomic():
            for client in self.viewer.server.get_clients().values():
                previous = np.asarray(client.camera.look_at, dtype=float)
                offset = np.asarray(client.camera.position, dtype=float) - previous
                client.camera.position = target + offset
                client.camera.look_at = target
            self.viewer.scene.camera_tracking_enabled = enabled
            self.viewer.scene.reset_tracking()
            self.viewer.scene.request_update()

    def render_payload(self, payload: dict[str, object]) -> None:
        self._latest_payload = payload
        if not self.viewer.has_clients():
            return
        # Viser's buffer calls asyncio.Event.set() synchronously in push().
        # Keep the entire display update on that event's owning loop; atomic()
        # only batches messages and does not make the event thread-safe.
        loop = self.viewer.server._websock_server.get_message_buffer().event_loop
        asyncio.run_coroutine_threadsafe(self._render_on_loop(payload), loop).result(timeout=5)

    async def _render_on_loop(self, payload: dict[str, object]) -> None:
        self._render_payload(payload)

    def render_idle(self) -> None:
        """Clear a stale rate even when the producer stops sending frames."""
        if self._last_frame_time is None or time.monotonic() - self._last_frame_time <= 1.0:
            return
        loop = self.viewer.server._websock_server.get_message_buffer().event_loop
        asyncio.run_coroutine_threadsafe(self._show_idle_on_loop(), loop).result(timeout=5)

    async def _show_idle_on_loop(self) -> None:
        self._fps_panel.content = f"**Reference Motion · {self.source} · 0.0 FPS**\n\nNo output"
        self._last_frame_time = None
        self._next_status_update = 0.0

    def _update_fps(self, payload: dict[str, object]) -> None:
        now = time.monotonic()
        self._last_frame_time = payload.get("frame_time", payload.get("retarget_frame_time", now))
        if now < self._next_status_update:
            return
        self._next_status_update = now + 0.5
        fps = payload.get("fps", payload.get("retarget_fps"))
        stale = now - self._last_frame_time > 1.0
        value = "0.0" if stale else ("—" if fps is None else f"{fps:.1f}")
        state = "No output" if stale else (
            "Human input held" if payload.get("paused") else "Live"
        )
        panel = f"**Reference Motion · {self.source} · {value} FPS**\n\n{state}"
        if self._fps_panel.content != panel:
            self._fps_panel.content = panel

    def _render_payload(self, payload: dict[str, object]) -> None:
        self._update_inference_controls(payload)
        self._update_fps(payload)
        if self.source == "Retarget":
            calibration = payload.get("ground_calibration", {})
            self._display_ground_z = float(calibration.get("display_ground_z_m", 0.0))
            self._floor.position = (0.0, 0.0, self._display_ground_z)
            self.model.geom_pos[self._floor_id, 2] = self._display_ground_z
            samples = calibration.get("samples")
            progress = "" if samples is None else f" ({samples}/{calibration['required_samples']})"
            details = (
                f"**Ground calibration #{calibration.get('revision', 0)}**\n\n"
                f"{calibration.get('message', 'Waiting for calibration')}{progress}\n\n"
                f"Estimated tracking ground Z: **{self._display_ground_z:+.4f} m**\n\n"
                f"Applied height correction: **{float(calibration.get('height_offset_m', 0.0)):+.4f} m**"
            )
            if samples is not None:
                ground_status = f"Calibrating {samples}/{calibration['required_samples']}"
            elif calibration.get("revision", 0):
                ground_status = "Calibrated"
            else:
                ground_status = calibration.get("message", "Waiting")
            panel = f"Ground: **{ground_status}**"
            height_state = payload.get("body_height_calibration")
            if height_state:
                height = height_state.get("height_m")
                value = "pending" if height is None else f"{height:.3f} m"
                if height_state.get("pending"):
                    value += " · calibrating"
                panel += f"\n\nHeight: **{value}**"
                details += f"\n\nBody height ({height_state['mode']}): {height_state['message']}"
            if self._calibration_panel.content != panel:
                self._calibration_panel.content = panel
            if self._details_panel.content != details:
                self._details_panel.content = details
        qpos = reference_qpos(self.model, payload)
        if qpos is None:
            return

        qpos_arr = np.asarray(qpos, dtype=np.float32).reshape(-1)
        self.data.qpos[:] = 0.0
        self.data.qvel[:] = 0.0
        self.data.qpos[: min(self.model.nq, qpos_arr.shape[0])] = qpos_arr[: self.model.nq]
        # Display only: preserve the floor-relative reference delivered to WBC.
        self.data.qpos[2] += self._display_ground_z
        mujoco.mj_kinematics(self.model, self.data)
        # Submit robot and human transforms as one display frame.
        with self.viewer.server.atomic():
            self.viewer.sync()
            self._update_xrobot_frames(payload)

    def _update_xrobot_frames(self, payload: dict[str, object]) -> None:
        if not self.show_xrobot_frames:
            if self._xrobot_axes is not None:
                self._xrobot_axes.visible = False
            return

        names_raw = payload.get(XROBOT_BODY_NAMES_KEY)
        pos_raw = payload.get(XROBOT_BODY_POS_W_KEY)
        quat_raw = payload.get(XROBOT_BODY_QUAT_W_KEY)
        if names_raw is None or pos_raw is None or quat_raw is None:
            if self._xrobot_axes is not None:
                self._xrobot_axes.visible = False
            return

        count = len(names_raw)
        body_pos_w = np.asarray(pos_raw, dtype=np.float32)
        body_quat_w = np.asarray(quat_raw, dtype=np.float32)
        if count == 0 or body_pos_w.shape != (count, 3) or body_quat_w.shape != (count, 4):
            if self._xrobot_axes is not None:
                self._xrobot_axes.visible = False
            return

        # One instanced node replaces per-body position/quaternion messages.
        # Translate its parent once; keep input poses untouched.
        if self._xrobot_axes is None:
            self._xrobot_axes = self.viewer.server.scene.add_batched_axes(
                "/fixed_bodies/xrobot",
                batched_positions=body_pos_w,
                batched_wxyzs=body_quat_w,
                axes_length=0.2,
                axes_radius=0.01,
            )
        else:
            self._xrobot_axes.batched_positions = body_pos_w
            self._xrobot_axes.batched_wxyzs = body_quat_w
        self._xrobot_axes.position = (0.0, 0.0, self._display_ground_z)
        self._xrobot_axes.visible = True

    def close(self) -> None:
        self.viewer.close()
