"""Lightweight conversion; message construction happens on the ROS worker."""

from robot_common.ros.common import unix_ns_to_stamp


def robot_state_to_message(snapshot, *, message_type, time_type):
  message = message_type()
  message.header.stamp = unix_ns_to_stamp(snapshot.capture_unix_ns, time_type=time_type)
  for name in ("robot", "joint_names", "source_kind", "stream_id", "sequence", "source_tick", "source_monotonic_ns", "sim_time_ns", "sim_time_valid"):
    value = getattr(snapshot, name)
    setattr(message, name, list(value) if name == "joint_names" else value)
  state = snapshot.state
  for target, source in (("joint_pos", "joint_pos"), ("joint_vel", "joint_vel"), ("root_quat_wxyz", "root_quat_w"), ("base_ang_vel_b", "base_ang_vel_b"), ("projected_gravity_b", "projected_gravity_b")):
    setattr(message, target, getattr(state, source).tolist())
  return message


def control_status_to_message(snapshot, *, message_type, time_type):
  message = message_type()
  message.header.stamp = unix_ns_to_stamp(snapshot.capture_unix_ns, time_type=time_type)
  for name in ("stream_id", "sequence", "control_step", "source_tick", "source_tick_valid", "capture_monotonic_ns", "fsm_state", "policy_registration", "fsm_transitioned", "policy_paused", "entry_ramp_complete"):
    setattr(message, name, getattr(snapshot, name))
  return message


def robot_state_from_message(message, *, expected_robot, expected_joint_names):
  """Read published proprioception and source metadata without ROS imports."""
  import numpy as np
  from robot_common.ros.common import validate_stream_id, validate_uint64
  from robot_common.ros.common import stamp_to_unix_ns
  from robot_common.ros.snapshots import RobotStateSnapshot
  from robot_common.ros.state_types import RobotState

  try:
    if message.robot != expected_robot:
      raise ValueError(f"RobotState robot must be {expected_robot!r}")
    names = tuple(message.joint_names)
    if names != tuple(expected_joint_names):
      raise ValueError("RobotState joint_names must match canonical profile order")
    stream_id = validate_stream_id(message.stream_id)
    integers = {name: validate_uint64(getattr(message, name), name) for name in (
      "sequence", "source_tick", "source_monotonic_ns", "sim_time_ns",
    )}
    if not isinstance(message.sim_time_valid, bool):
      raise ValueError("RobotState sim_time_valid must be a bool")
    capture_ns = stamp_to_unix_ns(message.header.stamp)
    timestamp_ns = integers["sim_time_ns"] if message.sim_time_valid else capture_ns
    state = RobotState(timestamp_ns * 1e-9,
      *(np.asarray(getattr(message, name), dtype=np.float32) for name in (
        "joint_pos", "joint_vel", "root_quat_wxyz", "base_ang_vel_b",
        "projected_gravity_b",
      )), source_tick=integers["source_tick"])
    return RobotStateSnapshot(state, message.robot, names, message.source_kind,
      stream_id, integers["source_tick"], capture_ns, integers["source_monotonic_ns"],
      integers["sim_time_ns"], message.sim_time_valid,
      sequence=integers["sequence"])
  except AttributeError as exc:
    raise ValueError(f"RobotState message is missing required fields: {exc}") from exc


def hand_state_to_message(snapshot, *, message_type, time_type):
  message = message_type()
  message.header.stamp = unix_ns_to_stamp(snapshot.capture_unix_ns, time_type=time_type)
  for name in ("robot", "name", "source_kind", "stream_id", "sequence", "source_monotonic_ns"):
    setattr(message, name, getattr(snapshot, name))
  for name in ("joint_names", "joint_pos", "joint_vel", "position_raw", "speed_raw", "current_raw", "motor_state"):
    setattr(message, name, list(getattr(snapshot, name)))
  message.motor_feedback_valid = snapshot.motor_feedback_valid
  return message


def hand_state_from_message(message, *, expected_robot, expected_name, expected_joint_names):
  """Read measured hands without ROS imports or assumptions about joint limits."""
  import numpy as np
  from robot_common.ros.common import validate_stream_id, validate_uint64
  from robot_common.ros.common import stamp_to_unix_ns
  from robot_common.ros.snapshots import HandStateSnapshot
  try:
    if message.robot != expected_robot or message.name != expected_name:
      raise ValueError("HandState robot/name does not match selected hand")
    names = tuple(message.joint_names)
    if (not names or not all(names) or len(set(names)) != len(names)
        or names != tuple(expected_joint_names)):
      raise ValueError("HandState joint_names must match the configured joint order")
    values = []
    for name in ("joint_pos", "joint_vel"):
      value = np.asarray(getattr(message, name), dtype=float)
      if name == "joint_vel" and value.shape == (0,):
        values.append(())
        continue
      if value.shape != (len(names),) or not np.isfinite(value).all():
        raise ValueError(f"HandState {name} must contain one finite value per joint")
      values.append(tuple(value.tolist()))
    if message.source_kind not in {"robot", "simulator"}:
      raise ValueError("HandState source_kind must be robot or simulator")
    sequence = validate_uint64(message.sequence, "sequence")
    native = {key: tuple(getattr(message, key, ())) for key in
              ("position_raw", "speed_raw", "current_raw", "motor_state")}
    if any(v and len(v) != len(names) for v in native.values()):
      raise ValueError("HandState motor feedback must be empty or match the joint count")
    return HandStateSnapshot(message.robot, message.name, names, *values,
      validate_stream_id(message.stream_id), sequence, stamp_to_unix_ns(message.header.stamp),
      validate_uint64(message.source_monotonic_ns, "source_monotonic_ns"),
      source_kind=message.source_kind, sequence=sequence,
      motor_feedback_valid=getattr(message, "motor_feedback_valid", False), **native)
  except AttributeError as exc:
    raise ValueError(f"HandState message is missing required fields: {exc}") from exc
