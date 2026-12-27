"""Strict offline conversion configuration and recording-specific output feature schema."""
from copy import deepcopy
from pathlib import Path
import math

import numpy as np

import yaml

from robot_dataset_tools.lerobot_layout import display_hands
from robot_dataset_tools.lerobot_adapters import FIELDS, LEGACY, fields_for, HUMAN_BODY_COMPONENTS, HUMAN_HAND_COMPONENTS


SOURCE_META = ('present', 'valid', 'fresh', 'repeated', 'record_index',
    'bag_timestamp_ns', 'header_timestamp_ns', 'age_ns', 'sequence', 'stream_changed')


def load_config(path, settings=None):
    data = yaml.safe_load(Path(path).read_text())
    if settings:
        data.update(deepcopy(settings))
    if not isinstance(data, dict) or set(data)-{'selection', 'video'} != {
        'schema_version','schema','fps','max_age_s','image_size','sources','outputs'}:
        raise ValueError('invalid conversion config keys')
    if data['schema_version'] != 2 or data['schema'] not in ('compact_v1', 'g1_compact_v1'):
        raise ValueError('unsupported conversion schema')
    if 'video' in data:
        video = data['video']
        if (not isinstance(video, dict) or set(video) != {'crf', 'gop'} or
                type(video['crf']) is not int or not 0 <= video['crf'] <= 51 or
                type(video['gop']) is not int or not 1 <= video['gop'] <= 1000):
            raise ValueError('Invalid H.264 settings')
    if type(data['fps']) is not int or not 1 <= data['fps'] <= 1000:
        raise ValueError('fps must be an integer in [1,1000]')
    if not isinstance(data['max_age_s'], (int,float)) or not math.isfinite(data['max_age_s']) or data['max_age_s'] <= 0:
        raise ValueError('max_age_s must be positive and finite')
    if data['image_size'] is not None and (not isinstance(data['image_size'], list)
        or len(data['image_size']) != 2 or any(
        type(v) is not int or v <= 0 or v % 2 for v in data['image_size'])):
        raise ValueError('image_size must be null (original size) or even positive H,W')
    if not isinstance(data['sources'], dict) or not data['sources']:
        raise ValueError('sources must be a nonempty mapping')
    for name, spec in data['sources'].items():
        if not isinstance(name,str) or not name.isidentifier() or not isinstance(spec,dict):
            raise ValueError('invalid source')
        allowed = {'topics','adapter','adapters','output','required','retained','requires_hands','max_age_s'}
        if set(spec)-allowed or not {'topics','output'} <= set(spec):
            raise ValueError(f'invalid source config: {name}')
        if ('adapter' in spec) == ('adapters' in spec):
            raise ValueError(f'choose adapter or adapters: {name}')
        if not isinstance(spec['topics'],dict) or set(spec['topics']) != {'real','sim'}:
            raise ValueError(f'source needs real/sim topics: {name}')
        for key in ('required','retained','requires_hands'):
            if key in spec and type(spec[key]) is not bool:
                raise ValueError(f'{name}.{key} must be bool')
        age = spec.get('max_age_s',data['max_age_s'])
        if not isinstance(age,(int,float)) or not math.isfinite(age) or age <= 0:
            raise ValueError(f'{name}.max_age_s must be positive and finite')
        for topic in spec['topics'].values():
            if topic is not None and (not isinstance(topic,str) or not topic.startswith('/')):
                raise ValueError(f'invalid topic: {topic}')
        adapters = spec.get('adapters', dict.fromkeys(('real','sim'),spec.get('adapter')))
        if set(adapters) != {'real','sim'} or any(a not in FIELDS for a in adapters.values()):
            raise ValueError(f'unknown adapter: {name}')
        if FIELDS[adapters['real']] != FIELDS[adapters['sim']]:
            raise ValueError(f'real/sim field contracts differ: {name}')
        if (adapters['real'] == 'image') != (adapters['sim'] == 'image'):
            raise ValueError(f'real/sim image contracts differ: {name}')
        if not isinstance(spec['output'],str) or not spec['output'] or '/' in spec['output']:
            raise ValueError(f'invalid output prefix: {name}')
    for mode in ('real','sim'):
        topics = [s['topics'][mode] for s in data['sources'].values() if s['topics'][mode]]
        if len(topics) != len(set(topics)):
            raise ValueError(f'duplicate topic mapping for {mode}')
    selection = data.get('selection')
    if selection is not None:
        if not isinstance(selection, dict) or set(selection) != {'state_source','states','pause_fields'}:
            raise ValueError('selection needs state_source, states and pause_fields')
        if not isinstance(selection['state_source'],str) or selection['state_source'] not in data['sources']:
            raise ValueError('selection state_source must name a configured source')
        if (not isinstance(selection['states'],list) or not selection['states'] or
                any(not isinstance(s,str) or not s for s in selection['states'])):
            raise ValueError('selection states must be a nonempty list of names')
        if not isinstance(selection['pause_fields'],list):
            raise ValueError('selection pause_fields must be a list')
        for field in selection['pause_fields']:
            if (not isinstance(field,str) or field.count('.') != 1 or
                    field.split('.')[0] not in data['sources'] or not field.split('.')[1].isidentifier()):
                raise ValueError('selection pause_fields must be source.field names')
    build_features(data)  # Also reject output collisions and invalid components.
    return data


def resolved_sources(config, mode):
    if mode not in ('real','sim'):
        raise ValueError('mode must be real or sim')
    return {name: dict(deepcopy(spec), topic=spec['topics'][mode],
        adapter=spec.get('adapter',spec.get('adapters',{}).get(mode)))
        for name,spec in config['sources'].items()}


def input_features(config, image_shapes=None):
    features = {}
    def add(name, dtype, size, names=None):
        if name in features or name in ('timestamp','frame_index','episode_index','index','task_index'):
            raise ValueError(f'duplicate/reserved feature: {name}')
        features[name] = dict(dtype=dtype,shape=(size,),names=names or [f'{name}[{i}]' for i in range(size)])
    for name, spec in config['sources'].items():
        adapter = spec.get('adapter',spec.get('adapters',{}).get('real'))
        if adapter == 'image':
            output = spec['output']
            if output in features:
                raise ValueError(f'duplicate feature: {output}')
            shape = (image_shapes or {}).get(output)
            if shape is None and config['image_size'] is not None:
                shape = (*config['image_size'],3)
            features[output] = dict(dtype='video',shape=shape,names=['height','width','channels'])
        layout = config.get('layout', LEGACY)
        for field,desc in fields_for(adapter, name, layout).items():
            key = spec['output']+'.'+field
            names = None
            if adapter in ('lowstate', 'robot_state', 'reference') and field in ('joint_pos', 'joint_vel'):
                label = {'joint_pos':'q','joint_vel':'dq'}.get(field,field)
                names = [label+'.'+joint.removesuffix('_joint') for joint in layout['joint_names']]
            elif adapter == 'hand_state' or field in ('left_joint_pos', 'right_joint_pos'):
                side = field.split('_')[0] if adapter == 'reference' else name.split('_')[0]
                label = 'dq' if field == 'joint_vel' else 'q' if field in (
                    'joint_pos','left_joint_pos','right_joint_pos') else field
                names = [label+'.'+joint.removesuffix('_joint') for joint in display_hands(layout)[side]]
            if field == 'joint_poses' and desc.size == 168:
                names = list(HUMAN_BODY_COMPONENTS)
            if field in ('left_hand_rot6d_local','right_hand_rot6d_local'):
                side = field.split('_')[0]
                names = list(HUMAN_HAND_COMPONENTS[side])
            if field == 'root_pos_w':
                names = ['root.'+axis for axis in 'xyz']
            elif field == 'root_quat_wxyz':
                names = ['root.q'+axis for axis in 'wxyz']
            elif field == 'base_ang_vel_b':
                names = ['ang_vel.'+axis for axis in 'xyz']
            elif field == 'projected_gravity_b':
                names = ['gravity.'+axis for axis in 'xyz']
            if field == 'paused':
                names = ['paused']
            add(key, desc.dtype, desc.size, names)
    return features


def build_features(config, image_shapes=None):
    inputs = input_features(config, image_shapes)
    features = {}
    if not isinstance(config['outputs'],dict) or not config['outputs']:
        raise ValueError('outputs must be a nonempty mapping')
    for name,parts in config['outputs'].items():
        if not isinstance(name,str) or not name or '/' in name or name in (
            'timestamp','frame_index','episode_index','index','task_index'):
            raise ValueError(f'invalid/reserved output: {name}')
        if not isinstance(parts,list) or not parts or any(p not in inputs for p in parts):
            raise ValueError(f'invalid output components: {name}')
        specs = [inputs[p] for p in parts]
        if any(s['dtype'] == 'video' for s in specs):
            if len(specs) != 1:
                raise ValueError('video outputs require exactly one video component')
            features[name] = deepcopy(specs[0])
        else:
            features[name] = dict(dtype=np.result_type(*[s['dtype'] for s in specs]).name,
                shape=(sum(s['shape'][0] for s in specs),),
                names=[n for s in specs for n in s['names']])
    return features


def output_layout(config):
    inputs = input_features(config)
    result = {}
    for name,parts in config['outputs'].items():
        offset = 0
        result[name] = []
        for part in parts:
            if inputs[part]['dtype'] == 'video':
                result[name].append(dict(field=part))
                continue
            size = inputs[part]['shape'][0]
            result[name].append(dict(field=part,start=offset,stop=offset+size))
            offset += size
    return result
