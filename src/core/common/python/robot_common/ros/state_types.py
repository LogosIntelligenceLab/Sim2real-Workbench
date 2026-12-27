"""Validated runtime boundary types."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class RobotState:
  timestamp_s: float
  joint_pos: np.ndarray
  joint_vel: np.ndarray
  root_quat_w: np.ndarray
  base_ang_vel_b: np.ndarray
  projected_gravity_b: np.ndarray
  root_pos_w: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float32))

  source_tick: int | None = None

  def __post_init__(self) -> None:
    dof = np.asarray(self.joint_pos).size
    _vector(self.joint_pos, dof, "joint_pos")
    _vector(self.joint_vel, dof, "joint_vel")
    _vector(self.root_quat_w, 4, "root_quat_w")
    _vector(self.base_ang_vel_b, 3, "base_ang_vel_b")
    _vector(self.projected_gravity_b, 3, "projected_gravity_b")
    _vector(self.root_pos_w, 3, "root_pos_w")
    if not np.isfinite(self.timestamp_s):
      raise ValueError("timestamp_s must be finite")
    norm = float(np.linalg.norm(self.root_quat_w))
    if abs(norm - 1.0) > 1e-3:
      raise ValueError("root_quat_w must be normalized")

  @property
  def dof(self) -> int:
    return int(self.joint_pos.size)


@dataclass(frozen=True)
class JointCommand:
  position: np.ndarray
  velocity: np.ndarray
  stiffness: np.ndarray
  damping: np.ndarray
  torque: np.ndarray

  def __post_init__(self) -> None:
    dof = np.asarray(self.position).size
    for name in ("position", "velocity", "stiffness", "damping", "torque"):
      _vector(getattr(self, name), dof, name)

  @classmethod
  def zeros(cls, dof: int) -> "JointCommand":
    value = np.zeros(dof, dtype=np.float32)
    return cls(value.copy(), value.copy(), value.copy(), value.copy(), value.copy())


def _vector(value: np.ndarray, length: int, name: str) -> None:
  array = np.asarray(value)
  if array.dtype != np.float32:
    raise ValueError(f"{name} dtype {array.dtype} != float32")
  if array.shape != (length,):
    raise ValueError(f"{name} shape {array.shape} != ({length},)")
  if not np.all(np.isfinite(array)):
    raise ValueError(f"{name} contains non-finite values")
