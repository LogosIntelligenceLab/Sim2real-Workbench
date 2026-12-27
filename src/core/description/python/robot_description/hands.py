"""Revo2 contract: radians, canonical ROS joint order; optional at application level."""

import json
from pathlib import Path

# The G1 dataset adapter reads the same hand device as the runtime. No ROS or
# device plugin is required to inspect an archived recording.
_DEVICE = json.loads((Path(__file__).resolve().parents[2] / 'profiles/devices/revo2.json').read_text())
HANDS = ("left_hand", "right_hand")
JOINT_SUFFIXES = tuple(name.removeprefix('left_') for name in _DEVICE['left']['joints'])
DEFAULT_POSITION = tuple(_DEVICE['left']['rest'])
LOWER = tuple(_DEVICE['left']['lower'])
UPPER = tuple(_DEVICE['left']['upper'])
POSITION_EPS = _DEVICE['left']['tolerance']
COMMAND_TIMEOUT_NS = 300_000_000
STATE_TIMEOUT_NS = 300_000_000
REFERENCE_TIMEOUT_NS = 200_000_000


def joint_names(hand):
    if hand not in HANDS:
        raise ValueError(f"Unknown hand: {hand}")
    return tuple(_DEVICE[hand.removesuffix('_hand')]['joints'])


def topic(namespace, hand, kind):
    joint_names(hand)
    if kind not in {"command", "state"}:
        raise ValueError(kind)
    parts = namespace.strip('/').split('/') if namespace.strip('/') else []
    if any(not part or not part.replace('_', 'a').isalnum() or part[0].isdigit() for part in parts):
        raise ValueError("Invalid hand ROS namespace")
    return '/' + '/'.join(parts + ['hand', hand.removesuffix('_hand'), kind])
