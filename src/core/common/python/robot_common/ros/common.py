"""Dependency-free ROS naming and Unix timestamp helpers for onboard Python 3.8+."""

import os
import re
import uuid

UINT64_MAX = (1 << 64) - 1


CAMERA_TOPIC_ROOT = "camera"
DEFAULT_CAMERA = "head_rgb"
ROBOT_STATE_TOPIC = "robot/state"
CONTROL_STATUS_TOPIC = "control/status"
ROS_TIME_SEC_MAX = (1 << 31) - 1
_ROS_NAME_SEGMENT = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")


def is_ros_name_segment(value):
  return isinstance(value, str) and _ROS_NAME_SEGMENT.fullmatch(value) is not None


def is_ros_namespace(value, allow_empty=False):
  if not isinstance(value, str):
    return False
  namespace = value.strip("/")
  if not namespace:
    return allow_empty
  return all(is_ros_name_segment(part) for part in namespace.split("/"))


def camera_raw_topic(name):
  return f"{CAMERA_TOPIC_ROOT}/{name}/image_raw"


def camera_compressed_topic(name):
  return f"{camera_raw_topic(name)}/compressed"


def ros_node_namespace():
  return os.environ.get("ROS_NAMESPACE", "")


def realm_topic(topic, namespace):
  if topic.startswith("/"):
    return topic
  namespace = namespace.strip("/")
  return f"/{namespace}/{topic}" if namespace else f"/{topic}"


def unix_ns_to_stamp(timestamp_ns, *, time_type):
  if not isinstance(timestamp_ns, int) or isinstance(timestamp_ns, bool):
    raise ValueError("header timestamp must be an integer")
  if not 0 <= timestamp_ns <= (1 << 64) - 1:
    raise ValueError("header timestamp must fit uint64")
  seconds, nanoseconds = divmod(timestamp_ns, 1_000_000_000)
  if seconds > ROS_TIME_SEC_MAX:
    raise ValueError("header timestamp does not fit builtin_interfaces/Time")
  stamp = time_type()
  stamp.sec, stamp.nanosec = seconds, nanoseconds
  return stamp


def stamp_to_unix_ns(stamp):
  seconds, nanoseconds = getattr(stamp, "sec", None), getattr(stamp, "nanosec", None)
  if not isinstance(seconds, int) or isinstance(seconds, bool):
    raise ValueError("header.stamp.sec must be an integer")
  if not isinstance(nanoseconds, int) or isinstance(nanoseconds, bool):
    raise ValueError("header.stamp.nanosec must be an integer")
  if not 0 <= seconds <= ROS_TIME_SEC_MAX:
    raise ValueError("header.stamp.sec is outside the supported Unix range")
  if not 0 <= nanoseconds < 1_000_000_000:
    raise ValueError("header.stamp.nanosec must be in [0, 1e9)")
  return seconds * 1_000_000_000 + nanoseconds


def hand_topic(name, channel="state"):
  if name not in {"left_hand", "right_hand"} or channel not in {"state", "command", "action", "status", "info", "tactile"}:
    raise ValueError("invalid hand topic")
  return f"hand/{name.removesuffix('_hand')}/{channel}"


def validate_stream_id(value: object) -> str:
  if not isinstance(value, str):
    raise ValueError("stream_id must be a string")
  try:
    parsed = uuid.UUID(value)
  except (ValueError, AttributeError) as exc:
    raise ValueError("stream_id must be a canonical lowercase UUID v4") from exc
  if parsed.version != 4 or str(parsed) != value:
    raise ValueError("stream_id must be a canonical lowercase UUID v4")
  return value

def validate_uint64(value: object, name: str) -> int:
  if not isinstance(value, int) or isinstance(value, bool):
    raise ValueError(f"{name} must be an integer")
  if value < 0 or value > UINT64_MAX:
    raise ValueError(f"{name} must fit uint64")
  return value
