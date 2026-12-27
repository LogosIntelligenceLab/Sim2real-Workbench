"""Immutable snapshots with explicit source identity and clock semantics."""

from __future__ import annotations

from dataclasses import dataclass

from robot_common.ros.state_types import RobotState
from robot_common.ros.common import ROBOT_STATE_TOPIC, CONTROL_STATUS_TOPIC


@dataclass(frozen=True)
class RobotStateSnapshot:
  state: RobotState
  robot: str
  joint_names: tuple[str, ...]
  source_kind: str
  stream_id: str
  source_tick: int
  capture_unix_ns: int
  source_monotonic_ns: int
  sim_time_ns: int = 0
  sim_time_valid: bool = False
  sequence: int = 0
  generation: int = 0

  def __post_init__(self) -> None:
    if self.source_kind not in {"simulator", "robot"}:
      raise ValueError("source_kind must be simulator or robot")
    if len(self.joint_names) != self.state.dof or len(set(self.joint_names)) != self.state.dof:
      raise ValueError("snapshot joint identity must match state")
    # Never allow a worker to observe mutable live physics/native buffers.
    values = []
    for name in ("joint_pos", "joint_vel", "root_quat_w", "base_ang_vel_b", "projected_gravity_b", "root_pos_w"):
      value = getattr(self.state, name).copy()
      value.setflags(write=False)
      values.append(value)
    object.__setattr__(self, "state", RobotState(self.state.timestamp_s, *values, source_tick=self.state.source_tick))

  @property
  def identity(self) -> tuple[str, int]:
    return self.stream_id, self.source_tick


@dataclass(frozen=True)
class ControlStatusSnapshot:
  stream_id: str
  control_step: int
  source_tick: int
  source_tick_valid: bool
  capture_unix_ns: int
  capture_monotonic_ns: int
  fsm_state: str
  policy_registration: str
  fsm_transitioned: bool
  policy_paused: bool
  entry_ramp_complete: bool
  sequence: int = 0
  generation: int = 0

  @property
  def identity(self) -> tuple[str, int]:
    # A new control step can consume the same source tick and change FSM/pause.
    return self.stream_id, self.control_step


@dataclass(frozen=True)
class HandStateSnapshot:
  robot: str
  name: str
  joint_names: tuple[str, ...]
  joint_pos: tuple[float, ...]
  joint_vel: tuple[float, ...]
  stream_id: str
  sample_index: int
  capture_unix_ns: int
  source_monotonic_ns: int
  source_kind: str = "robot"
  sequence: int = 0
  generation: int = 0
  motor_feedback_valid: bool = False
  position_raw: tuple[int, ...] = ()
  speed_raw: tuple[int, ...] = ()
  current_raw: tuple[int, ...] = ()
  motor_state: tuple[int, ...] = ()

  @property
  def identity(self):
    return self.stream_id, self.sample_index
