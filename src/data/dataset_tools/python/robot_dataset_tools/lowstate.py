"""Side-effect-free LowState mapping for offline recorded robot observations."""

import numpy as np

from robot_common.rotations import quat_conj, quat_rotate
from robot_common.ros.state_types import RobotState


MESSAGE_TYPE = 'unitree_hg/msg/LowState'


def checked_motor_ids(ids, count):
  if (not isinstance(ids, list) or len(ids) != count or
      not all(type(i) is int and 0 <= i < 35 for i in ids) or len(set(ids)) != count):
    raise ValueError('invalid or missing LowState motor_ids')
  return ids


def low_state_to_robot_state(state, motor_ids, received_s):
  quat = np.asarray(_field(state, "quaternion", "imu_state", "quaternion"), dtype=np.float32)
  gravity = quat_rotate(quat_conj(quat), np.array([0, 0, -1], dtype=np.float32))
  ids = np.asarray(motor_ids, dtype=np.int64)
  tick = state.get("tick") if isinstance(state, dict) else getattr(state, "tick", None)
  return RobotState(received_s,
    np.asarray(_field(state, "joint_pos", "motor_state", "q"), dtype=np.float32)[ids],
    np.asarray(_field(state, "joint_vel", "motor_state", "dq"), dtype=np.float32)[ids],
    quat, np.asarray(_field(state, "gyroscope", "imu_state", "gyroscope"), dtype=np.float32), gravity,
    source_tick=None if tick is None else int(tick))


def _field(value, direct, nested, attribute):
  if isinstance(value, dict):
    if direct in value:
      return value[direct]
    container = value[nested]
  else:
    if hasattr(value, direct):
      return getattr(value, direct)
    container = getattr(value, nested)
  return [getattr(item, attribute) for item in container] if attribute in {"q", "dq"} else getattr(container, attribute)
