"""Offline, ROS-free field contracts for compact datasets.

Only training components are adapted. Complete selected messages remain in the
external archive; validity is reported there, never as extra training columns.
"""
from dataclasses import dataclass
import math

import numpy as np

from robot_dataset_tools.lerobot_layout import legacy_layout
from robot_dataset_tools.lowstate import MESSAGE_TYPE, low_state_to_robot_state


@dataclass(frozen=True)
class Field:
    size: int
    dtype: str = 'float32'


def floats(**sizes):
    return {name: Field(size) for name, size in sizes.items()}


LEGACY = legacy_layout()


def fields_for(adapter, source, layout=None):
    contract = layout or LEGACY
    count = len(contract['joint_names'])
    hands = contract['hand_joints']
    if adapter in ('lowstate', 'robot_state'):
        return floats(joint_pos=count, joint_vel=count, root_quat_wxyz=4,
                      base_ang_vel_b=3, projected_gravity_b=3)
    if adapter == 'reference':
        return floats(joint_pos=count, root_pos_w=3, root_quat_wxyz=4,
                      **{s+'_joint_pos': len(joints) for s, joints in hands.items()})
    if adapter == 'hand_state':
        side = source.split('_')[0]
        size = len(hands[side])
        fields = floats(joint_pos=size)
        if side not in contract.get('position_only', ()):
            fields['joint_vel'] = Field(size)
        return fields
    return FIELDS[adapter]


FIELDS = {
    **{key: fields_for(key, 'left_state') for key in ('lowstate', 'robot_state', 'reference', 'hand_state')},
    'human_aligned': {'joint_poses': Field(168, 'float64'),
        **floats(left_hand_rot6d_local=90, right_hand_rot6d_local=90),
        'paused': Field(1, 'bool')},
    'image': {}, 'archive': {},
}
TYPES = {
    'lowstate': MESSAGE_TYPE, 'robot_state': 'robot_interfaces/msg/RobotState',
    'reference': 'robot_interfaces/msg/RobotReference',
    'human_aligned': 'robot_interfaces/msg/HumanBodyReference',
    'hand_state': 'robot_interfaces/msg/HandState', 'image': 'sensor_msgs/msg/CompressedImage',
}
HUMAN_NAMES = ('Pelvis', 'Left_Hip', 'Right_Hip', 'Spine1', 'Left_Knee', 'Right_Knee',
    'Spine2', 'Left_Ankle', 'Right_Ankle', 'Spine3', 'Left_Foot', 'Right_Foot', 'Neck',
    'Left_Collar', 'Right_Collar', 'Head', 'Left_Shoulder', 'Right_Shoulder',
    'Left_Elbow', 'Right_Elbow', 'Left_Wrist', 'Right_Wrist', 'Left_Hand', 'Right_Hand')
HUMAN_BODY_COMPONENTS = tuple(f'{joint.lower()}.{axis}' for joint in HUMAN_NAMES
    for axis in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'))
# Original SMPL-H order; first matrix column then second column.
HUMAN_HAND_COMPONENTS = {side: tuple(f'{side}.{finger}{joint}.{axis}'
    for finger in ('index', 'middle', 'pinky', 'ring', 'thumb') for joint in (1, 2, 3)
    for axis in ('r00', 'r10', 'r20', 'r01', 'r11', 'r21')) for side in ('left', 'right')}
HUMAN_COMPONENTS = HUMAN_BODY_COMPONENTS + HUMAN_HAND_COMPONENTS['left'] + HUMAN_HAND_COMPONENTS['right']


def reorder(values, names, expected):
    if len(names) != len(set(names)) or set(names) != set(expected):
        raise ValueError('joint identity mismatch')
    values = np.asarray(values)
    if values.shape != (len(names),):
        raise ValueError('joint vector shape mismatch')
    return values[[list(names).index(name) for name in expected]]


def adapt(adapter, message, source_name, layout=None):
    """Return arrays, per-field valid flags, and errors; never replace bad values silently."""
    contract = layout or LEGACY
    joints = contract['joint_names']
    hand_joints = contract['hand_joints']
    fields = fields_for(adapter, source_name, layout)
    values = {name: getattr(message, name) for name in fields if hasattr(message, name)}
    invalid = set()
    errors = []
    try:
        if adapter == 'lowstate':
            ids = layout['motor_ids'] if layout else range(len(joints))
            state = low_state_to_robot_state(message, ids, 0.)
            values.update(joint_pos=state.joint_pos, joint_vel=state.joint_vel,
                root_quat_wxyz=state.root_quat_w, base_ang_vel_b=state.base_ang_vel_b,
                projected_gravity_b=state.projected_gravity_b)
        elif adapter == 'robot_state':
            if message.robot != contract['robot']:
                raise ValueError('robot identity mismatch')
            for key in ('joint_pos','joint_vel'):
                values[key] = reorder(values[key], message.joint_names, joints)
        elif adapter == 'reference':
            assets = (layout['asset'],) if layout else LEGACY['assets']
            if message.schema_version != 2 or message.asset not in assets:
                raise ValueError('unsupported RobotReference schema/asset')
            hands = {hand.name: hand for hand in message.hands}
            if len(hands) != len(message.hands) or set(hands) - {s+'_hand' for s in hand_joints}:
                raise ValueError('invalid reference hands')
            for side in hand_joints:
                hand = hands.get(side+'_hand')
                if hand is not None:
                    values[side+'_joint_pos'] = reorder(hand.joint_pos, hand.joint_names, hand_joints[side])
                    if not hand.valid:
                        invalid.add(side+'_joint_pos')
        elif adapter == 'hand_state':
            side = source_name.split('_')[0]
            expected = hand_joints[side]
            if message.name != side+'_hand' or (layout and message.robot != contract['robot']):
                raise ValueError('hand identity mismatch')
            for key in values:
                if len(values[key]) == len(expected):
                    values[key] = reorder(values[key], message.joint_names, expected)
            if not layout and not message.motor_feedback_valid and message.source_kind != 'simulator':
                invalid.update(fields)
        elif adapter == 'human_aligned':
            if tuple(message.joint_names) != HUMAN_NAMES:
                raise ValueError('human joint order mismatch')
            for side in ('left','right'):
                if not getattr(message, side+'_hand_valid'):
                    invalid.add(side+'_hand_rot6d_local')
    except (AttributeError, ValueError, TypeError, IndexError) as exc:
        errors.append(str(exc))
        invalid.update(fields)
    result, valid = {}, {}
    for name, field in fields.items():
        try:
            value = np.asarray(values[name]).reshape(-1)
            if value.shape != (field.size,) or not np.isfinite(value).all():
                raise ValueError('missing/nonfinite/wrong shape')
            if 'quat' in name and abs(float(np.linalg.norm(value))-1.) > 1e-3:
                invalid.add(name)
            result[name] = value.astype(field.dtype)
            valid[name] = name not in invalid
        except (KeyError, ValueError, TypeError, OverflowError):
            result[name] = np.zeros(field.size, dtype=field.dtype)
            valid[name] = False
    return result, valid, errors


def message_fields(value):
    # MCAP dynamic messages keep fields in slots and have an empty __dict__.
    slots = [name for cls in type(value).__mro__ for name in getattr(cls,'__slots__',())]
    return tuple(dict.fromkeys(name for name in slots + list(getattr(value,'__dict__',{}))
        if not name.startswith('_')))


def json_value(value):
    """Lossless integers and explicit nonfinite markers; original CDR remains archived."""
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else {'nonfinite_float': str(value)}
    if isinstance(value, (list, tuple, np.ndarray, bytes, bytearray)):
        return [json_value(v) for v in value]
    if isinstance(value,dict):
        return {key:json_value(v) for key,v in value.items()}
    if hasattr(value, '__dict__') or hasattr(value, '__slots__'):
        return {key:json_value(getattr(value,key)) for key in message_fields(value)}
    if isinstance(value, np.generic):
        return json_value(value.item())
    raise TypeError(f'unsupported decoded value {type(value)}')
