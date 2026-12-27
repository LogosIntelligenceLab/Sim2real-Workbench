"""Recording-local joint contracts. No installed device or ROS graph is needed."""
from copy import deepcopy


def legacy_layout():
    from robot_description.hands import joint_names
    from robot_description.motion_contracts import RPD_G1_JOINT_NAMES
    return dict(robot='g1', joint_names=RPD_G1_JOINT_NAMES,
                assets=('g1_29dof', 'g1_29dof_revo2'),
                hand_joints={s: joint_names(s+'_hand') for s in ('left', 'right')})


def _names(names):
    return (isinstance(names, list) and names and all(isinstance(n, str) and n for n in names)
            and len(set(names)) == len(names))


def display_hands(layout):
    """Drivers may use the same local joint names on both sides."""
    hands = layout['hand_joints']
    shared = set(hands.get('left', ())) & set(hands.get('right', ()))
    return {side: [side+'_'+j if j in shared else j for j in joints]
            for side, joints in hands.items()}


def body_topics(template, profile):
    topics = template['sources']['body_state']['topics'].copy()
    if profile.get('platform'):
        topics['real'] = '/robot/state'
    return topics


def bind_recording(template, profile, mode):
    """Resolve template fields once per collection, before selecting frames."""
    if not profile.get('platform') and not {'robot', 'asset', 'joint_names', 'hand_joints', 'motor_ids'}.intersection(profile):
        return dict(template, schema='g1_compact_v1')
    hands = profile.get('hand_joints', {})
    if (not all(isinstance(profile.get(k), str) and profile[k] for k in ('robot', 'asset'))
            or not _names(profile.get('joint_names')) or not isinstance(hands, dict)
            or set(hands) - {'left', 'right'} or not all(map(_names, hands.values()))
            or bool(profile.get('hand_id')) != bool(hands)):
        raise ValueError('invalid recording layout')
    config = deepcopy(template)
    config['layout'] = layout = {key: profile[key] for key in ('robot', 'asset', 'joint_names')}
    layout.update(hand_joints=hands, hand_id=profile.get('hand_id'), hand_driver=profile.get('hand_driver'))
    names = list(layout['joint_names']) + [j for side in display_hands(layout).values() for j in side]
    if len({j.removesuffix('_joint') for j in names}) != len(names):
        raise ValueError('ambiguous joint labels in recording')
    if profile.get('platform'):
        config['schema'] = 'platform_compact_v1'
        body = config['sources']['body_state']
        body['topics'] = body_topics(template, profile)
        body.pop('adapters', None)
        body['adapter'] = 'robot_state'
    else:
        legacy = legacy_layout()
        original = layout['robot'] == legacy['robot'] and tuple(layout['joint_names']) == tuple(legacy['joint_names'])
        config['schema'] = 'g1_compact_v1' if original else 'native_compact_v1'
        if mode == 'real':
            from robot_dataset_tools.lowstate import checked_motor_ids
            ids = profile.get('motor_ids')
            if ids is None and original:
                ids = list(range(len(layout['joint_names'])))
            layout['motor_ids'] = checked_motor_ids(ids, len(layout['joint_names']))
    omit = set()
    sides = set()
    for name, spec in list(config['sources'].items()):
        adapter = spec.get('adapter', spec.get('adapters', {}).get(mode))
        if adapter == 'hand_state':
            side = name.split('_')[0]
            if side not in ('left', 'right'):
                raise ValueError('hand_state source must start with left_ or right_')
            topic = spec['topics'][mode]
            if (side in hands) != (topic in profile['topics']):
                raise ValueError(f'hand topic and recording layout disagree: {topic}')
            if side in hands:
                sides.add(side)
            else:
                del config['sources'][name]
                omit.update(spec['output']+'.'+field for field in ('joint_pos', 'joint_vel'))
        elif adapter == 'reference':
            omit.update(spec['output']+'.'+side+'_joint_pos' for side in ('left', 'right') if side not in hands)
    if sides != set(hands):
        raise ValueError('missing hand_state source for selected assembly')
    omit_fields(config, omit)
    return config


def omit_fields(config, omitted):
    for name, parts in list(config['outputs'].items()):
        kept = [p for p in parts if p not in omitted]
        if kept:
            config['outputs'][name] = kept
        else:
            del config['outputs'][name]
