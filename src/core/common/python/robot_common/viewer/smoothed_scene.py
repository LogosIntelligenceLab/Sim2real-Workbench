"""mjviser scene extension with stable root tracking for live retarget poses."""

from __future__ import annotations

import math
import time

import mujoco
import numpy as np
from mjviser import ViserMujocoScene


class SmoothedTrackingScene(ViserMujocoScene):
    """Filter mjviser's scene offset before it reaches any rendered objects.

    The retarget root can bob vertically and jitter horizontally. Keeping the
    first root height and filtering its ground-plane motion makes the robot,
    floor, and overlays move together through mjviser's normal update path.
    """

    def __init__(self, server, model: mujoco.MjModel, *, num_envs: int,
                 tracking_time_constant_s: float = 0.4) -> None:
        self._tracking_time_constant_s = tracking_time_constant_s
        self.reset_tracking()
        super().__init__(server, model, num_envs=num_envs)

    def reset_tracking(self) -> None:
        self._filtered_offset: np.ndarray | None = None
        self._tracking_height: float | None = None
        self._last_tracking_time: float | None = None

    def _update_visualization_locked(
        self, body_xpos: np.ndarray, body_xmat: np.ndarray,
        mocap_pos: np.ndarray, mocap_quat: np.ndarray, env_idx: int,
        scene_offset: np.ndarray, mj_data: mujoco.MjData | None = None,
    ) -> None:
        if self.camera_tracking_enabled and self._tracked_body_id is not None:
            now = time.monotonic()
            desired = np.asarray(scene_offset, dtype=float).copy()
            if self._filtered_offset is None:
                self._filtered_offset = desired
                self._tracking_height = float(desired[2])
            else:
                assert self._last_tracking_time is not None
                dt = min(max(now - self._last_tracking_time, 0.0), 0.1)
                alpha = -math.expm1(-dt / self._tracking_time_constant_s)
                self._filtered_offset[:2] += alpha * (desired[:2] - self._filtered_offset[:2])
                self._filtered_offset[2] = self._tracking_height
            self._last_tracking_time = now
            scene_offset = self._filtered_offset.copy()
        else:
            self.reset_tracking()
        super()._update_visualization_locked(
            body_xpos, body_xmat, mocap_pos, mocap_quat, env_idx, scene_offset, mj_data,
        )
