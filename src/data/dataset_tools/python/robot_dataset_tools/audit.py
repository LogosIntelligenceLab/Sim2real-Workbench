"""Read-only raw collection diagnostics. Never aligns, filters or rewrites messages."""
from collections import Counter
from dataclasses import dataclass
from functools import lru_cache
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import tarfile
import time

import yaml


def load_profile(path):
    data = yaml.safe_load(Path(path).read_text())
    if data.get('schema_version') != 2 or type(data.get('ros_domain_id')) is not int or not 0 <= data['ros_domain_id'] <= 232:
        raise ValueError('full raw recording requires schema_version 2 and a valid ROS domain')
    topics = data['topics']
    if not isinstance(topics, dict) or not topics:
        raise ValueError('explicit topic mapping is required')
    for name, spec in topics.items():
        if not name.startswith('/') or name.endswith('/image_raw') or name == '/human_motion':
            raise ValueError(f'unsupported raw recording topic: {name}')
        if not {'type', 'required', 'retained'} <= set(spec) or set(spec) - {'type', 'required', 'retained', 'heartbeat'} or '/msg/' not in spec['type']:
            raise ValueError(f'invalid topic specification: {name}')
        if name in ('/robot/state', '/sim/robot/state') and spec['type'] != 'robot_interfaces/msg/RobotState':
            raise ValueError(f'invalid platform state type: {name}')
        if any(type(spec[k]) is not bool for k in ('required', 'retained')):
            raise ValueError(f'required/retained must be bool: {name}')
        if 'heartbeat' in spec and type(spec['heartbeat']) is not bool:
            raise ValueError(f'heartbeat must be bool: {name}')
    for key in ('discovery_s', 'stale_s'):
        if not math.isfinite(data[key]) or data[key] <= 0:
            raise ValueError(f'{key} must be positive and finite')
    return data


def qos_overrides(profile):
    # BEST_EFFORT readers match both reliable and best-effort writers, including
    # official LowState variants. Retained readers explicitly request history.
    return {name: dict(history='keep_last', depth=256, reliability='reliable' if spec['retained'] else 'best_effort',
        durability='transient_local' if spec['retained'] else 'volatile')
        for name, spec in profile['topics'].items()}


def ros_qos(value):
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    return QoSProfile(depth=value['depth'], reliability=ReliabilityPolicy.RELIABLE
        if value['reliability'] == 'reliable' else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if value['durability'] == 'transient_local'
        else DurabilityPolicy.VOLATILE)


def graph_snapshot(node, profile):
    result = {}
    for topic, spec in profile['topics'].items():
        endpoints = []
        for p in node.get_publishers_info_by_topic(topic):
            endpoints.append(dict(node_name=p.node_name, node_namespace=p.node_namespace,
                type=p.topic_type, gid=bytes(p.endpoint_gid).hex(), qos=str(p.qos_profile),
                reliability=p.qos_profile.reliability.name, durability=p.qos_profile.durability.name))
        result[topic] = dict(expected_type=spec['type'], publishers=endpoints)
    return result


def _finite(values):
    return all(math.isfinite(float(v)) for v in values)


def _standard_body(topic, profile):
    spec = (profile or {}).get('topics', {}).get(topic, {})
    return spec.get('type') == 'robot_interfaces/msg/HumanBodyInput' if spec else topic == '/human/body_input'


def validity(topic, msg, profile=None):
    """None means the schema provides no verified tracking-validity test."""
    # The effective recording profile freezes the joint order independently of
    # the packages installed on this machine. Older recordings used G1.
    platform = (profile or {}).get('platform', False) or 'joint_names' in (profile or {})
    if platform:
        robot, joints = profile.get('robot'), profile.get('joint_names')
        if (not robot or not profile.get('asset') or not joints or not all(joints)
                or len(set(joints)) != len(joints)):
            return False
        count = len(joints)
    else:
        from robot_dataset_tools.lerobot_layout import legacy_layout
        legacy = legacy_layout()
        robot, joints = legacy['robot'], legacy['joint_names']
        count = len(joints)
    if topic.endswith('/robot/state'):
        from robot_common.ros.messages import robot_state_from_message
        try:
            robot_state_from_message(msg, expected_robot=robot, expected_joint_names=joints)
            if topic.startswith('/sim/'):
                return msg.source_kind == 'simulator' and msg.sim_time_valid
            return msg.source_kind == 'robot' and not msg.sim_time_valid
        except (ValueError, TypeError):
            return False
    if topic.endswith('/headset'):
        return bool(msg.valid)
    if topic in ('/pico/hands', '/pico/controllers'):
        return bool(msg.left_valid and msg.right_valid)
    if topic.endswith('/trackers'):
        return bool(msg.available and len(msg.pose_valid) and all(msg.pose_valid))
    if topic in ('/pico/body_raw', '/robot/body') or _standard_body(topic, profile):
        poses = list(msg.joint_poses)
        return len(poses) == 168 and _finite(poses) and all(
            sum(x*x for x in poses[i+3:i+7]) > 1e-16 for i in range(0,168,7))
    if topic == '/robot/reference':
        if platform and (msg.asset != profile['asset'] or msg.schema_version != 2):
            return False
        return (len(msg.joint_pos) == count and _finite(msg.joint_pos)
                and _finite(msg.root_quat_wxyz) and sum(x*x for x in msg.root_quat_wxyz) > 1e-16)
    if topic.endswith('/robot/action'):
        if platform and (msg.robot != robot or tuple(msg.joint_names) != tuple(joints)):
            return False
        return all(len(getattr(msg,k)) == count and _finite(getattr(msg,k)) for k in ('q_target','kp','kd'))
    if topic.endswith('/fusion_odom'):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        return bool(msg.header.frame_id and msg.child_frame_id and (msg.header.stamp.sec or msg.header.stamp.nanosec)
            and _finite([p.x,p.y,p.z,q.x,q.y,q.z,q.w]) and q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w > 1e-16)
    if platform and '/hand/' in topic and 'hand_joints' in profile:
        side, channel = topic.rsplit('/', 2)[-2:]
        hands = profile['hand_joints']
        if not isinstance(hands, dict) or side not in hands:
            return False
        expected = hands[side]
        if (not isinstance(expected, list) or not expected or
                not all(isinstance(joint, str) and joint for joint in expected) or
                len(set(expected)) != len(expected)):
            return False
        if channel not in ('command', 'control') and msg.name != side + '_hand':
            return False
        if channel in ('state', 'command', 'action', 'info', 'capabilities', 'telemetry', 'control') and list(msg.joint_names) != expected:
            return False
        if channel in ('command', 'action'):
            return len(msg.joint_pos) == len(expected) and _finite(msg.joint_pos)
        if channel in ('info', 'capabilities'):
            if channel == 'capabilities' and (msg.robot != robot or msg.side != side or
                    msg.hand_id != profile.get('hand_id') or msg.driver != profile.get('hand_driver', msg.driver)):
                return False
            low, high = msg.position_min_rad, msg.position_max_rad
            return (len(low) == len(high) == len(expected) and _finite(low) and _finite(high)
                    and all(a < b for a, b in zip(low, high)))
        if channel == 'telemetry':
            return (len(msg.effort_nm) in (0, len(expected)) and _finite(msg.effort_nm)
                    and len(msg.stalled) in (0, len(expected))
                    and len(msg.temperature_sensors) == len(msg.temperature_c) and _finite(msg.temperature_c))
        if channel == 'tactile':
            return (bool(msg.sensor) and len(msg.pressure_pa) == msg.rows * msg.columns
                    and len(msg.force_xyz_n) in (0, 3) and _finite(msg.pressure_pa) and _finite(msg.force_xyz_n))
        if channel in ('control', 'control_action'):
            target = msg.command if channel == 'control_action' else msg
            modes = {'velocity': ('joint_vel',), 'effort': ('effort_nm',),
                     'impedance': ('joint_pos', 'stiffness_nm_rad', 'damping_nm_s_rad')}
            if target.mode not in modes or list(target.joint_names) != expected:
                return False
            active = () if channel == 'control_action' and msg.reason.endswith('_stop') else modes[target.mode]
            return all(len(getattr(target, key)) == (len(expected) if key in active else 0)
                       and _finite(getattr(target, key)) for keys in modes.values() for key in keys)
    if '/hand/' in topic and topic.endswith('/state'):
        from robot_common.ros.messages import hand_state_from_message
        if platform:
            # External hands may lack a raw motor channel. Verify the reported
            # shape and identity without applying the fixed Revo2 joint order.
            instance = topic.rsplit('/', 2)[1]
            hand = instance + '_hand' if instance in ('left', 'right') else instance
            try:
                hand_state_from_message(msg, expected_robot=robot, expected_name=hand,
                    expected_joint_names=msg.joint_names)
                return msg.source_kind == ('simulator' if topic.startswith('/sim/') else 'robot')
            except (ValueError, TypeError):
                return False
        if getattr(msg, 'source_kind', None) == 'simulator':
            from robot_description.hands import HANDS, joint_names
            hand = topic.rsplit('/', 2)[1] + '_hand'
            if hand not in HANDS:
                return False
            try:
                hand_state_from_message(msg, expected_robot=robot, expected_name=hand,
                    expected_joint_names=joint_names(hand))
                return True
            except (ValueError, TypeError):
                return False
        from robot_description.hands import joint_names
        expected = joint_names(topic.rsplit('/', 2)[1] + '_hand')
        return (tuple(msg.joint_names) == tuple(expected) and len(msg.joint_pos) == len(msg.joint_vel) == len(expected)
            and _finite(msg.joint_pos) and _finite(msg.joint_vel)
            and bool(msg.motor_feedback_valid))
    if '/hand/' in topic and topic.endswith('/status'):
        return bool(msg.connected)
    if topic.endswith('/compressed'):
        return bool(msg.data and msg.format)
    if topic.endswith(('/frame_metadata', '/calibration')):
        return isinstance(json.loads(msg.data), dict)
    return None


_DIAGNOSTIC_FIELDS = (
    'stream_id','sequence','sample_timestamp_ns','receive_timestamp_ns','sdk_timestamp_ns',
    'body_timestamp_ns','source_stream_id','source_sequence','source_sample_timestamp_ns',
    'paused','ground_calibration_revision','ground_calibration_complete','control_step',
    'fsm_state','policy_paused','connected','left_valid','right_valid','left_is_active',
    'right_is_active','valid','available','child_frame_id','dropped_packets','tick','motor_feedback_valid',
    'source_kind','source_tick','source_monotonic_ns','sim_time_ns','sim_time_valid',
)
_HAND_FIELDS = tuple(side + '_hand_' + field for side in ('left', 'right')
    for field in ('valid', 'source', 'sample_timestamp_ns', 'source_stream_id',
                  'source_sequence', 'read_timestamp_ns'))


@lru_cache(maxsize=128)
def _diagnostic_fields(message_type, body):
    keys = _DIAGNOSTIC_FIELDS + (_HAND_FIELDS if body else ())
    schema = getattr(message_type, 'get_fields_and_field_types', None)
    # Generated ROS schemas are fixed. Dynamic objects used by diagnostic views
    # and tests still need instance-level discovery.
    if schema:
        fields = schema()
        return tuple(k for k in keys if k in fields)
    return keys


@dataclass(frozen=True, slots=True)
class MessageObservation:
    stamp: int | None
    fields: dict
    source_clock: int | None
    valid: bool | None
    error: str | None


def observe_message(topic, msg, profile=None):
    """Inspect each message once, shared by session and episode statistics."""
    fields = {}
    header = getattr(msg, 'header', None)
    stamp = None
    if header is not None:
        stamp = header.stamp.sec*10**9+header.stamp.nanosec
        fields['frame_id'] = header.frame_id
    missing = _MISSING
    standard_body = _standard_body(topic, profile)
    for key in _diagnostic_fields(type(msg), standard_body or topic == '/robot/body'):
        value = getattr(msg, key, missing)
        if value is not missing:
            fields[key] = value
    clock = (fields.get('body_timestamp_ns') if topic == '/pico/body_raw'
             else fields.get('sample_timestamp_ns') if standard_body or topic == '/pico/controllers' else None)
    if topic.endswith('/fusion_odom'):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        fields.update(position=[p.x,p.y,p.z], quaternion_xyzw=[q.x,q.y,q.z,q.w],
            covariance=list(msg.pose.covariance))
    error = None
    try:
        if topic.endswith(('/frame_metadata', '/calibration')):
            fields['metadata'] = json.loads(msg.data)
            valid = isinstance(fields['metadata'], dict)
        else:
            valid = validity(topic, msg, profile)
    except (ValueError, TypeError, AttributeError) as exc:
        error, valid = str(exc), False
    return MessageObservation(stamp, fields, clock, valid, error)


_MISSING = object()


class StreamStats:
    def __init__(self):
        self.count = self.bytes = self.invalid = self.unknown = self.valid = 0
        self.first_ns = self.last_ns = self.last_valid_ns = None
        self.stamp_first = self.stamp_last = None
        self.stamp_regressions = self.stamp_zero = 0
        self.streams = {}
        self.sequence_gaps = self.sequence_regressions = self.repeated_sequence = 0
        self.fields = {}
        self.source_clock = self.source_clock_changed_ns = None
        self.errors = Counter()

    def receive(self, topic, msg, receive_ns, size=0, profile=None):
        self.receive_observation(observe_message(topic, msg, profile), receive_ns, size)

    def receive_observation(self, observation, receive_ns, size=0):
        self.count += 1
        self.bytes += size
        self.first_ns = receive_ns if self.first_ns is None else self.first_ns
        self.last_ns = receive_ns
        stamp = observation.stamp
        if stamp is not None:
            self.stamp_zero += stamp == 0
            self.stamp_regressions += self.stamp_last is not None and stamp < self.stamp_last
            self.stamp_first = stamp if self.stamp_first is None else self.stamp_first
            self.stamp_last = stamp
        self.fields.update(observation.fields)
        clock = observation.source_clock
        if clock:
            if clock != self.source_clock:
                self.source_clock_changed_ns = receive_ns
            self.source_clock = clock
        if 'stream_id' in observation.fields and 'sequence' in observation.fields:
            stream, sequence = observation.fields['stream_id'], observation.fields['sequence']
            previous = self.streams.get(stream)
            if previous is not None:
                self.sequence_gaps += max(0, sequence-previous-1)
                self.sequence_regressions += sequence < previous
                self.repeated_sequence += sequence == previous
            self.streams[stream] = sequence
        if observation.error is not None:
            self.errors[observation.error] += 1
        valid = observation.valid
        if valid is None:
            self.unknown += 1
        elif valid:
            self.valid += 1
            self.last_valid_ns = receive_ns
        else:
            self.invalid += 1

    def report(self):
        value = dict(vars(self))
        value['hz'] = ((self.count-1)*1e9/(self.last_ns-self.first_ns)
            if self.count > 1 and self.last_ns > self.first_ns else 0.)
        return value


def issues(profile, graph, stats, now_ns):
    result = {}
    for topic, spec in profile['topics'].items():
        state = stats[topic]
        publishers = graph[topic]['publishers']
        notes = []
        if not publishers:
            notes.append('no_publisher')
        if any(p['type'] != spec['type'] for p in publishers):
            notes.append('type_mismatch')
        if spec['retained'] and any(p['durability'] != 'TRANSIENT_LOCAL' for p in publishers):
            notes.append('metadata_publisher_not_transient_local')
        if len(publishers) > 1:
            notes.append('multiple_publishers_ambiguous_source')
        if not state.count:
            notes.append('no_messages')
        elif (not spec['retained'] or spec.get('heartbeat', False)) and now_ns-state.last_ns > profile['stale_s']*1e9:
            notes.append('stale_reception')
        disconnected = topic.startswith('/hand/') and topic.endswith('/status') and state.fields.get('connected') is False
        if disconnected or (state.invalid and (state.last_valid_ns is None or now_ns-state.last_valid_ns > profile['stale_s']*1e9)):
            notes.append('invalid_tracking_or_disconnected')
        if state.source_clock_changed_ns is not None and now_ns-state.source_clock_changed_ns > profile['stale_s']*1e9:
            notes.append('source_clock_not_advancing')
        if state.stamp_zero:
            notes.append('zero_header_timestamp')
        if state.sequence_regressions or state.stamp_regressions:
            notes.append('timestamp_or_sequence_regression')
        if notes:
            result[topic] = notes
    return result


def blockers(profile, problems):
    # Official DDS publishers are not necessarily ROS nodes; ambiguous lowstate is
    # retained and prominently reported. Action/reference must be single-source.
    fatal = {'no_publisher','no_messages','stale_reception','type_mismatch',
             'invalid_tracking_or_disconnected','metadata_publisher_not_transient_local','source_clock_not_advancing'}
    return {t: notes for t, notes in problems.items() if profile['topics'][t]['required']
        and (fatal.intersection(notes) or (t != '/lowstate' and 'multiple_publishers_ambiguous_source' in notes))}


def write_json(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, indent=2, sort_keys=True)+'\n')
    temporary.replace(path)


def hash_file(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            digest.update(block)
    return dict(path=str(path), bytes=path.stat().st_size, sha256=digest.hexdigest())


def provenance(root, output, config, policy_configs, models, launch_files, argv):
    """Snapshot git changes, small untracked sources and referenced configs/models."""
    def git(*args):
        return subprocess.check_output(['git','-C',str(root),*args])
    result = dict(commit=git('rev-parse','HEAD').decode().strip(), argv=argv,
        environment={k:os.environ.get(k) for k in ('ROS_DOMAIN_ID','RMW_IMPLEMENTATION','CYCLONEDDS_URI',
            'ROS_LOCALHOST_ONLY','HF_HUB_OFFLINE','HF_HUB_DISABLE_TELEMETRY')}, files=[], untracked=[])
    (output/'git-status.txt').write_bytes(git('status','--short'))
    (output/'working-tree.patch').write_bytes(git('diff','--binary','HEAD'))
    (output/'index.patch').write_bytes(git('diff','--binary','--cached'))
    with tarfile.open(output/'untracked-sources.tar.gz','w:gz') as archive:
        for name in git('ls-files','--others','--exclude-standard','-z').decode().split('\0'):
            if not name:
                continue
            path = root/name
            if not path.is_file() or path.is_symlink() or output == path or output in path.parents:
                continue
            entry = hash_file(path)
            # Avoid large artifacts and known model/media formats, while retaining
            # their identity. No rclone or process environment/credentials are read.
            entry['included'] = path.stat().st_size <= 2*1024*1024 and path.suffix not in ('.onnx','.pt','.pth','.npz','.mcap','.so','.whl')
            if entry['included']:
                archive.add(path,arcname=name,recursive=False)
            result['untracked'].append(entry)
    model_paths = set(Path(p).resolve() for p in models)
    for i, path in enumerate([Path(config), *map(Path,policy_configs), *map(Path,launch_files)]):
        path = path.resolve()
        entry = hash_file(path)
        entry['snapshot'] = f'input-{i}-{path.name}'
        (output/entry['snapshot']).write_bytes(path.read_bytes())
        result['files'].append(entry)
        if str(path) in [str(Path(p).resolve()) for p in policy_configs]:
            data = yaml.safe_load(path.read_text())
            model = data.get('model_path')
            candidate = path.parent/model if model else path.with_suffix('.onnx')
            model_paths.add(candidate.resolve())
    result['models'] = [hash_file(p) if p.is_file() else dict(path=str(p), missing=True) for p in sorted(model_paths)]
    # Capture only project Python process command lines, not arbitrary processes.
    processes = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            command = (entry/'cmdline').read_bytes().decode().split('\0')[:-1]
            cwd = (entry/'cwd').resolve()
            if command and 'python' in Path(command[0]).name and cwd == root and any(
                v.startswith(('robot_recorder.', 'robot_dataset_tools.', 'scripts/')) for v in command[1:]):
                processes.append(dict(pid=int(entry.name), cwd=str(cwd), argv=command))
        except (OSError,UnicodeError):
            continue
    result['processes'] = processes
    return result


def inspect_bag(path, profile):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'), rosbag2_py.ConverterOptions('',''))
    actual = {t.name:t.type for t in reader.get_all_topics_and_types()}
    types = {name:get_message(typ) for name,typ in actual.items()}
    stats = {topic:StreamStats() for topic in profile['topics']}
    errors = []
    for topic,typ in actual.items():
        if topic not in profile['topics'] or typ != profile['topics'][topic]['type']:
            errors.append(f'unexpected topic/type: {topic} {typ}')
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        if topic in stats:
            stats[topic].receive(topic,deserialize_message(raw,types[topic]),stamp,len(raw),profile)
    del reader
    return dict(types=actual, errors=errors, stats={k:v.report() for k,v in stats.items()})
