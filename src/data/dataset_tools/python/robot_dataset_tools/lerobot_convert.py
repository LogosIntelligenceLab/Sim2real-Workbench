"""Configured MCAP -> LeRobot v2.1 files, without Torch, LeRobot or ROS runtime."""
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from dataclasses import dataclass
import gzip
import hashlib
import heapq
import io
import json
from pathlib import Path
import shutil
import threading
import uuid

import numpy as np
from PIL import Image

from robot_dataset_tools.lerobot_adapters import LEGACY, fields_for, TYPES, HUMAN_NAMES, adapt, json_value, message_fields
from robot_dataset_tools.lerobot_config import build_features, resolved_sources, output_layout, SOURCE_META
from robot_dataset_tools.lerobot_task import validate_instruction, validate_dataset_name, selected_paths
from robot_dataset_tools.lerobot_format import (
    FORMAT_VERSION, CHUNK_SIZE, DATA_PATH, VIDEO_PATH, DEFAULT_FEATURES, DatasetWriter,
    data_path, video_path, read_jsonlines, sample_indices,
    auto_downsample_height_width, get_feature_stats, parquet_schema, video_info,
)
from robot_dataset_tools.lerobot_layout import bind_recording, omit_fields


CORE = {
    'lowstate': ('joint_pos','joint_vel','root_quat_wxyz','base_ang_vel_b','projected_gravity_b'),
    'robot_state': ('joint_pos','joint_vel','root_quat_wxyz','base_ang_vel_b','projected_gravity_b'),
    'reference': ('joint_pos','root_pos_w','root_quat_wxyz'),
    'hand_state': ('joint_pos','joint_vel'), 'human_aligned': ('joint_poses',),
}


def dump(path, value):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')


def ticks(start_ns, end_ns, fps):
    """Integer arithmetic avoids long-episode drift; include a tick at the endpoint."""
    for k in range((end_ns-start_ns)*fps//1_000_000_000 + 1):
        yield start_ns + k*1_000_000_000//fps


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(4*1024*1024),b''):
            digest.update(chunk)
    return digest.hexdigest()


@dataclass
class Sample:
    index: int
    schema: object
    channel: object
    raw: object
    decoded: object = None

    def decode(self, factory):
        if self.decoded is None:
            decoder = factory.decoder_for(self.channel.message_encoding,self.schema)
            if decoder is None:
                raise ValueError(f'no CDR decoder for {self.channel.topic}')
            self.decoded = decoder(self.raw.data)
        return self.decoded


def bag_summary(path):
    from mcap.reader import make_reader
    counts, types = Counter(), {}
    first, last = None, None
    paths = sorted(path.glob('*.mcap'))
    if not paths:
        raise ValueError(f'no MCAP files: {path}')
    for part in paths:
        with part.open('rb') as stream:
            summary = make_reader(stream).get_summary()
            if summary is None or summary.statistics is None:
                raise ValueError(f'finalized MCAP summary required: {part}')
            stat = summary.statistics
            if not stat.message_count:
                continue
            first = stat.message_start_time if first is None else min(first,stat.message_start_time)
            last = stat.message_end_time if last is None else max(last,stat.message_end_time)
            for channel in summary.channels.values():
                typ = summary.schemas[channel.schema_id].name
                if channel.topic in types and types[channel.topic] != typ:
                    raise ValueError(f'message type changed for {channel.topic}')
                types[channel.topic] = typ
                counts[channel.topic] += stat.channel_message_counts.get(channel.id,0)
    if first is None:
        raise ValueError(f'empty bag: {path}')
    return dict(first_ns=first,last_ns=last,counts=dict(counts),types=types)


def bag_messages(path):
    from mcap.reader import make_reader
    with ExitStack() as stack:
        readers = [make_reader(stack.enter_context(p.open('rb'))).iter_messages()
            for p in sorted(path.glob('*.mcap'))]
        for index,(schema,channel,raw) in enumerate(heapq.merge(*readers,key=lambda value:value[2].log_time)):
            yield Sample(index,schema,channel,raw)


def stamp_ns(message):
    header = getattr(message,'header',None)
    return -1 if header is None else header.stamp.sec*10**9+header.stamp.nanosec


def sample_sources(path, sources, fps, summary, on_event=None):
    """Causal zero-order hold; pair body/reference by processing identity when available."""
    from mcap_ros2.decoder import DecoderFactory
    factory = DecoderFactory()
    topic_sources = {spec['topic']:name for name,spec in sources.items() if spec['topic']}
    latest, pending, pair = {}, {}, {}
    pair_names = {name for name,spec in sources.items() if spec['adapter'] in ('reference','human_aligned')}
    pair_enabled = len(pair_names) == 2
    streams = {}
    iterator = iter(bag_messages(path))
    event = next(iterator,None)
    for tick in ticks(summary['first_ns'],summary['last_ns'],fps):
        while event is not None and event.raw.log_time <= tick:
            if on_event is not None:
                on_event(event,factory)
            name = topic_sources.get(event.channel.topic)
            if name is not None:
                latest[name] = event
                if pair_enabled and name in pair_names:
                    # Decoding errors are reported by the sampled export, never hide the raw message.
                    try:
                        msg = event.decode(factory)
                        key = (msg.stream_id,msg.sequence,msg.sample_timestamp_ns)
                        if name in streams and streams[name] != msg.stream_id:
                            pending.clear()
                            pair.clear()
                        streams[name] = msg.stream_id
                        group = pending.setdefault(key,{})
                        group[name] = event
                        if set(group) == pair_names:
                            pair = group.copy()
                            del pending[key]
                        if len(pending) > 256:
                            del pending[next(iter(pending))]
                    except Exception:
                        pair.clear()
            event = next(iterator,None)
        selected = latest.copy()
        matched = bool(pair) and all(streams.get(n) == pair[n].decoded.stream_id for n in pair_names)
        if matched and any(not sources[n].get('required') for n in pair_names):
            matched = all(pair[n].index == latest[n].index for n in pair_names if sources[n].get('required'))
        if matched:
            selected.update(pair)
        yield tick, selected, matched, factory


def source_reason(spec, hands, summary):
    if spec.get('requires_hands') and not hands:
        return 'hardware_not_present'
    if spec['topic'] is None:
        return 'not_supported_in_mode'
    if not summary['counts'].get(spec['topic'],0):
        return 'no_messages'
    return None


def add_range(ranges, frame_index):
    """Append a frame to sorted half-open [start, stop) intervals."""
    if ranges and ranges[-1][1] == frame_index:
        ranges[-1][1] += 1
    else:
        ranges.append([frame_index,frame_index+1])


def state_allowed(state, allowed):
    """The wbc category accepts tracking states without renaming recorded FSM values."""
    if not isinstance(state, str) or not state:
        return False
    if 'wbc' in allowed:
        return state not in ('passive', 'fixstand', 'velocity')
    return state in allowed


class ModeSelection:
    """Observe all mode events (even between ticks); pauses never split episodes."""
    def __init__(self, config, sources):
        self.config, self.sources = config, sources
        self.selection = config['selection']
        self.source = self.selection['state_source']
        self.topic = sources[self.source]['topic']
        self.identity = None
        self.last_time = None
        self.epoch = 0

    def max_age_ns(self, source):
        return round(self.sources[source].get('max_age_s',self.config['max_age_s'])*1e9)

    def observe(self, event, factory):
        if event.channel.topic != self.topic:
            return
        try:
            message = event.decode(factory)
            state = message.fsm_state
            if not isinstance(state,str) or not state:
                raise ValueError('invalid FSM state')
            identity = (state,getattr(message,'stream_id',''))
        except Exception:
            identity = None
        if (identity != self.identity or self.last_time is None or
                event.raw.log_time-self.last_time > self.max_age_ns(self.source)):
            self.epoch += 1
        self.identity, self.last_time = identity, event.raw.log_time

    def decide(self, tick, selected, factory):
        if self.identity is None:
            return 'unknown_mode'
        if tick-self.last_time > self.max_age_ns(self.source):
            return 'stale_mode'
        state = self.identity[0]
        if not state_allowed(state, self.selection['states']):
            return 'mode:'+state
        unknown = False
        for field in self.selection['pause_fields']:
            source,attribute = field.split('.')
            sample = selected.get(source)
            if sample is None or tick-sample.raw.log_time > self.max_age_ns(source):
                unknown |= bool(self.sources[source].get('required'))
                continue
            try:
                value = getattr(sample.decode(factory),attribute)
                if type(value) is not bool:
                    raise ValueError('pause flag must be bool')
            except Exception:
                unknown |= bool(self.sources[source].get('required'))
                continue
            if value:
                return 'paused'
        return 'unknown_pause' if unknown else None


def required_source_reason(tick, selected, factory, sources, config, hands, cache):
    """Reject unavailable training inputs; cached validation avoids repeated decoding."""
    used = {part for parts in config['outputs'].values() for part in parts}
    for name, spec in sources.items():
        if not spec.get('required') or (spec.get('requires_hands') and not hands):
            continue
        sample = selected.get(name)
        if sample is None:
            return 'required_missing:'+name
        if not spec.get('retained') and tick-sample.raw.log_time > round(
                spec.get('max_age_s',config['max_age_s'])*1e9):
            return 'required_stale:'+name
        if name not in cache or cache[name][0] != sample.index:
            try:
                message = sample.decode(factory)
                adapter = spec['adapter']
                if adapter == 'image':
                    with Image.open(io.BytesIO(bytes(message.data))) as image:
                        image.verify()
                    valid = True
                else:
                    _, flags, issues = adapt(adapter,message,name,config.get('layout'))
                    fields = set(flags if adapter == 'hand_state' else CORE.get(adapter,())) | {
                        part.removeprefix(spec['output']+'.') for part in used
                        if part.startswith(spec['output']+'.')}
                    if adapter == 'reference' and 'layout' not in config:
                        targets = {hand.name for hand in message.hands}
                        fields -= {side+'_joint_pos' for side in ('left','right')
                            if not hands or side+'_hand' not in targets}
                    valid = not issues and all(flags.get(field,False) for field in fields)
                cache[name] = sample.index, valid
            except Exception:
                cache[name] = sample.index, False
        if not cache[name][1]:
            return 'required_invalid:'+name
    return None


def output_cameras(config, sources):
    used = {part for parts in config['outputs'].values() for part in parts}
    return {name:spec for name,spec in sources.items()
        if spec['adapter'] == 'image' and spec['output'] in used}


def plan_episode(path, config, mode, hands=True):
    """Select valid original-grid frames; quality gaps split output episodes."""
    summary = bag_summary(path)
    count = (summary['last_ns']-summary['first_ns'])*config['fps']//1_000_000_000 + 1
    plan = dict(raw_episode=path.parent.name,input_frames=count,segments=[],segment_cameras=[],excluded_frame_ranges={})
    sources = resolved_sources(config,mode)
    cameras = output_cameras(config,sources)
    selector = ModeSelection(config,sources) if config.get('selection') else None
    if selector:
        actual = summary['types'].get(selector.topic)
        if actual and actual != 'robot_interfaces/msg/ControlStatus':
            raise ValueError(f'selection requires ControlStatus on {selector.topic}, got {actual}')
    epoch, quality_epoch, cache = None, 0, {}
    for index,(tick,selected,matched,factory) in enumerate(sample_sources(
            path,sources,config['fps'],summary,on_event=selector.observe if selector else None)):
        reason = selector.decide(tick,selected,factory) if selector else None
        if reason is None:
            reason = required_source_reason(tick,selected,factory,sources,config,hands,cache)
            if reason is not None:
                quality_epoch += 1
        if reason is not None:
            add_range(plan['excluded_frame_ranges'].setdefault(reason,[]),index)
            continue
        current_epoch = (selector.epoch if selector else 0,quality_epoch)
        if epoch != current_epoch:
            plan['segments'].append([])
            available = {}
            plan['segment_cameras'].append(available)
            pending = cameras.copy()
            epoch = current_epoch
        add_range(plan['segments'][-1],index)
        # Count only images that can actually appear in this output episode.
        # A declared topic or a message outside the selected grid is insufficient.
        for name, spec in list(pending.items()):
            sample = selected.get(name)
            if sample is None or (spec.get('requires_hands') and not hands):
                continue
            if not spec.get('retained') and tick-sample.raw.log_time > round(
                    spec.get('max_age_s',config['max_age_s'])*1e9):
                continue
            try:
                with Image.open(io.BytesIO(bytes(sample.decode(factory).data))) as image:
                    rgb = image.convert('RGB')
                    available[name] = (rgb.height,rgb.width,3)
            except Exception:
                continue
            del pending[name]
    plan['selected_frames'] = sum(b-a for segment in plan['segments'] for a,b in segment)
    return plan


def bind_cameras(config, mode, plans):
    """LeRobot has one feature schema shared by every exported segment."""
    segments = [segment for plan in plans for segment in plan['segment_cameras']]
    cameras = output_cameras(config,resolved_sources(config,mode))
    omitted, shapes = {}, {}
    for name,spec in cameras.items():
        missing = [i for i,segment in enumerate(segments) if name not in segment]
        if missing:
            if spec.get('required'):
                raise ValueError(f'{name}: no usable images in output episodes {missing}')
            omitted[name] = missing
            continue
        if config['image_size'] is None:
            height,width,_ = segments[0][name]
            if width % 2 or height % 2:
                raise ValueError(f'original image dimensions must be even for yuv420p: {width}x{height}')
            shapes[spec['output']] = (height,width,3)
    # Preserve source mappings for the audit and leave the reusable template intact.
    config = dict(config, outputs=config['outputs'].copy())
    omit_fields(config, {cameras[name]['output'] for name in omitted})
    return config, shapes, omitted


def export_episode(dataset, path, config, mode, hands, out, episode_index, source_frame_ranges=None, *, instruction,
                   image_shapes, cancelled=None):
    instruction = validate_instruction(instruction)
    sources = resolved_sources(config,mode)
    summary = bag_summary(path)
    for name,spec in sources.items():
        actual = summary['types'].get(spec['topic'])
        expected = TYPES.get(spec['adapter'])
        if actual and expected and actual != expected:
            raise ValueError(f'{name}: expected {expected}, recorded {actual}')
    stats = {name: Counter() for name in sources}
    errors = Counter()
    cache, previous, stream_ids = {}, {}, {}
    records_written = set()
    features = build_features(config,image_shapes)
    used_fields = {p for parts in config['outputs'].values() for p in parts}
    quality = {p:dict(missing=[],invalid=[],stale=[]) for p in sorted(used_fields)}
    unmatched_ranges = []
    records_path = out/'samples'/f'episode_{episode_index:06d}.jsonl.gz'
    records_path.parent.mkdir(parents=True,exist_ok=True)
    audit_path = out/'frames'/f'episode_{episode_index:06d}.jsonl.gz'
    audit_path.parent.mkdir(parents=True,exist_ok=True)
    black = {config['outputs'][name][0]:np.zeros(spec['shape'],dtype=np.uint8)
        for name,spec in features.items() if spec['dtype'] == 'video'}
    source_map = {spec['topic']: name for name,spec in sources.items() if spec['topic']}
    required_failures = 0
    matched_frames = 0
    frame_index, range_index = -1, 0
    with gzip.open(records_path,'wt',encoding='utf8') as records, gzip.open(audit_path,'wt',encoding='utf8') as audit:
        for source_frame_index,(tick,selected,matched,factory) in enumerate(sample_sources(path,sources,config['fps'],summary)):
            if cancelled is not None and cancelled.is_set():
                raise KeyboardInterrupt
            if source_frame_ranges is not None:
                while range_index < len(source_frame_ranges) and source_frame_index >= source_frame_ranges[range_index][1]:
                    range_index += 1
                if range_index == len(source_frame_ranges):
                    break
                if source_frame_index < source_frame_ranges[range_index][0]:
                    continue
            frame_index += 1
            row = {}
            required_valid = True
            field_validity,source_meta = {},{}
            for name,spec in sources.items():
                sample = selected.get(name)
                if spec.get('requires_hands') and not hands:
                    sample = None
                adapter, prefix = spec['adapter'], spec['output']
                values = {field:np.zeros(desc.size,dtype=desc.dtype) for field,desc in fields_for(adapter, name, config.get('layout')).items()}
                valid = dict.fromkeys(values,False)
                picture, message, ok = black.get(prefix),None,False
                meta = np.array([0,0,0,0,-1,-1,-1,-1,-1,0],dtype=np.int64)
                if sample is not None:
                    if name not in cache or cache[name][0] != sample.index:
                        error = None
                        try:
                            message = sample.decode(factory)
                            if adapter == 'image':
                                with Image.open(io.BytesIO(bytes(message.data))) as im:
                                    rgb = im.convert('RGB')
                                    if config['image_size'] is not None:
                                        height,width = config['image_size']
                                        rgb = rgb.resize((width,height),Image.Resampling.BILINEAR)
                                    picture = np.asarray(rgb)
                                ok = True
                            else:
                                values,valid,issues = adapt(adapter,message,name,config.get('layout'))
                                ok = all(valid.get(field,False) for field in (valid if adapter == 'hand_state' else CORE.get(adapter,()))) and not issues
                                if issues:
                                    error = '; '.join(issues)
                        except Exception as exc:
                            error = f'{type(exc).__name__}: {exc}'
                        if error:
                            errors[f'{name}: {error}'] += 1
                        cache[name] = (sample.index,message,values,valid,picture,ok)
                        if sample.index not in records_written:
                            payload = json_value(message) if message is not None and adapter != 'image' else None
                            if adapter == 'image' and message is not None:
                                payload = {k:json_value(getattr(message,k)) for k in message_fields(message) if k != 'data'}
                                payload['data'] = dict(storage='original CDR in source collection (conversion_report.raw_root)',bytes=len(message.data),
                                    sha256=hashlib.sha256(bytes(message.data)).hexdigest())
                            records.write(json.dumps(dict(record_index=sample.index,source=name,
                                topic=sample.channel.topic,type=sample.schema.name,
                                bag_timestamp_ns=sample.raw.log_time,publish_timestamp_ns=sample.raw.publish_time,
                                payload=payload,error=error),allow_nan=False,separators=(',',':'))+'\n')
                            records_written.add(sample.index)
                    _,message,values,valid,picture,ok = cache[name]
                    age = tick-sample.raw.log_time
                    fresh = spec.get('retained',False) or age <= round(spec.get('max_age_s',config['max_age_s'])*1e9)
                    stream = getattr(message,'stream_id','')
                    stream_changed = bool(stream and name in stream_ids and stream_ids[name] != stream)
                    if stream:
                        stream_ids[name] = stream
                    repeated = previous.get(name) == sample.index
                    meta = np.array([1,ok,fresh,repeated,sample.index,sample.raw.log_time,
                        stamp_ns(message),age,getattr(message,'sequence',-1),stream_changed],dtype=np.int64)
                    previous[name] = sample.index
                    stats[name]['present'] += 1
                    stats[name]['valid'] += int(ok)
                    stats[name]['fresh'] += int(fresh)
                    stats[name]['repeated'] += int(repeated)
                    stats[name]['max_age_ns'] = max(stats[name]['max_age_ns'],age)
                else:
                    stats[name]['missing'] += 1
                source_meta[name] = meta.tolist()
                if spec.get('required') and (hands or not spec.get('requires_hands')):
                    required_valid &= bool(meta[1] and meta[2])
                if adapter == 'image':
                    row[prefix] = picture
                    valid = {prefix:ok}
                else:
                    valid = {prefix+'.'+field:flag for field,flag in valid.items()}
                for field,flag in valid.items():
                    if field not in used_fields:
                        continue
                    field_validity[field] = bool(flag)
                    if not meta[0]:
                        add_range(quality[field]['missing'],frame_index)
                    elif not flag:
                        add_range(quality[field]['invalid'],frame_index)
                    if meta[0] and not meta[2]:
                        add_range(quality[field]['stale'],frame_index)
                for field,value in values.items():
                    row[prefix+'.'+field] = value
            matched_frames += int(matched)
            if not matched:
                add_range(unmatched_ranges,frame_index)
            output = {}
            for name,parts in config['outputs'].items():
                output[name] = row[parts[0]] if features[name]['dtype'] == 'video' else np.concatenate(
                    [row[p] for p in parts]).astype(features[name]['dtype'],copy=False)
            required_failures += not required_valid
            if not required_valid:
                raise ValueError(f'required source unavailable at selected frame {source_frame_index}')
            audit.write(json.dumps(dict(frame_index=frame_index,bag_timestamp_ns=tick,
                source_frame_index=source_frame_index,source_grid_start_ns=summary['first_ns'],
                sources=source_meta,field_validity=field_validity,reference_body_matched=matched),
                allow_nan=False,separators=(',',':'))+'\n')
            dataset.add_frame(output,task=instruction)
            if frame_index % (config['fps']*10) == 0:
                print(f'  episode {episode_index}: {frame_index} frames',flush=True)
    if frame_index < 0:
        raise ValueError('refusing to save an empty selected episode')
    dataset.save_episode()
    missing = {name:reason for name,spec in sources.items() if (reason:=source_reason(spec,hands,summary))}
    mapped = set(source_map)
    return dict(raw_episode=str(path.parent.name),frames=frame_index+1,summary=summary,
        source_frame_ranges=source_frame_ranges or [[0,frame_index+1]],
        missing_sources=missing,source_stats={k:dict(v) for k,v in stats.items()},
        quality_frame_ranges=quality,reference_body_unmatched_ranges=unmatched_ranges,
        errors=dict(errors),frames_with_required_missing_invalid_or_stale=required_failures,
        sampled_message_records=len(records_written),reference_body_matched_frames=matched_frames,
        topic_inventory={topic:dict(type=summary['types'][topic],messages=count,
            source=source_map.get(topic),full_rate_storage='raw MCAP',
            sampled_storage='samples JSONL and configured features' if topic in source_map else None)
            for topic,count in summary['counts'].items()},
        raw_only_topics=sorted(set(summary['counts'])-mapped))


def validate_dataset(root, repo_id, expected_features, expected_counts, archive_root, config=None, *, instruction, hands=True):
    """Read the v2.1 metadata/Parquet independently and decode every video frame."""
    import av
    import pyarrow.parquet as pq
    info = json.loads((root/'meta/info.json').read_text())
    tasks = read_jsonlines(root/'meta/tasks.jsonl')
    episodes = read_jsonlines(root/'meta/episodes.jsonl')
    episode_stats = read_jsonlines(root/'meta/episodes_stats.jsonl')
    if tasks != [dict(task_index=0, task=instruction)]:
        raise ValueError('LeRobot task instruction mismatch')
    videos = {k for k, s in expected_features.items() if s['dtype'] == 'video'}
    expected_info = dict(codebase_version=FORMAT_VERSION, robot_type=(config or {}).get('layout', LEGACY)['robot'],
        total_episodes=len(expected_counts), total_frames=sum(expected_counts), total_tasks=1,
        total_videos=len(expected_counts)*len(videos), chunks_size=CHUNK_SIZE,
        total_chunks=(len(expected_counts)+CHUNK_SIZE-1)//CHUNK_SIZE,
        data_path=DATA_PATH, video_path=VIDEO_PATH if videos else None,
        splits={'train': f'0:{len(expected_counts)}'})
    if any(info.get(k) != v for k, v in expected_info.items()):
        raise ValueError('LeRobot format/count/path metadata mismatch')
    fps = info['fps']
    if type(fps) is not int or fps <= 0 or (config and fps != config['fps']):
        raise ValueError('LeRobot frame rate mismatch')
    if episodes != [dict(episode_index=i, tasks=[instruction], length=n)
            for i, n in enumerate(expected_counts)]:
        raise ValueError('LeRobot episode metadata mismatch')
    if [s['episode_index'] for s in episode_stats] != list(range(len(expected_counts))):
        raise ValueError('LeRobot episode statistics index mismatch')
    features = {**expected_features, **DEFAULT_FEATURES}
    if set(info['features']) != set(features):
        raise ValueError('unexpected/missing LeRobot features')
    for name, spec in features.items():
        actual = info['features'][name]
        if (actual['dtype'] != spec['dtype'] or tuple(actual['shape']) != tuple(spec['shape'])
                or actual['names'] != spec['names']):
            raise ValueError(f'feature contract mismatch: {name}')
    if len(list((root/'data').rglob('*.parquet'))) != len(expected_counts):
        raise ValueError('unexpected/missing episode tables')
    if len(list((root/'videos').rglob('*.mp4'))) != len(expected_counts)*len(videos):
        raise ValueError('unexpected/missing episode videos')
    offset = 0
    for episode,count in enumerate(expected_counts):
        table = pq.read_table(root/data_path(episode))
        if table.schema != parquet_schema(features):
            raise ValueError('Parquet feature type/shape mismatch')
        if table.num_rows != count:
            raise ValueError('episode table length mismatch')
        for key, expected in (('task_index', np.zeros(count)),
                ('episode_index', np.full(count, episode)), ('frame_index', np.arange(count)),
                ('index', np.arange(offset, offset+count))):
            if not np.array_equal(table[key].to_numpy(), expected):
                raise ValueError(f'LeRobot frame index mismatch: {key}')
        stats = episode_stats[episode]['stats']
        if set(stats) != set(features):
            raise ValueError('missing/unexpected feature statistics')
        for key, spec in features.items():
            current = stats[key]
            shape = (3, 1, 1) if spec['dtype'] == 'video' else tuple(spec['shape'])
            if set(current) != {'min', 'max', 'mean', 'std', 'count'}:
                raise ValueError(f'invalid statistics keys: {key}')
            for name, value in current.items():
                value = np.asarray(value)
                if value.shape != ((1,) if name == 'count' else shape) or not np.isfinite(value).all():
                    raise ValueError(f'invalid statistics shape/value: {key}.{name}')
            expected_samples = len(sample_indices(count)) if spec['dtype'] == 'video' else count
            if current['count'] != [expected_samples] or np.any(np.asarray(current['std']) < 0):
                raise ValueError(f'invalid statistics count/std: {key}')
            if spec['dtype'] != 'video':
                values = np.asarray(table[key].to_pylist(), dtype=spec['dtype'])
                if not np.isfinite(values).all():
                    raise ValueError(f'nonfinite exported values: {key}')
                calculated = get_feature_stats(values, keepdims=values.ndim == 1)
                if any(not np.allclose(current[name], value, rtol=1e-5, atol=1e-6)
                        for name, value in calculated.items()):
                    raise ValueError(f'feature statistics mismatch: {key}')
        with gzip.open(archive_root/'frames'/f'episode_{episode:06d}.jsonl.gz','rt') as stream:
            audit = [json.loads(line) for line in stream]
        if len(audit) != count or [r['frame_index'] for r in audit] != list(range(count)):
            raise ValueError('audit frame count/order mismatch')
        bag_times = np.array([r['bag_timestamp_ns'] for r in audit],dtype=np.int64)
        source_indices = np.array([r['source_frame_index'] for r in audit],dtype=np.int64)
        if np.any(np.diff(source_indices) <= 0):
            raise ValueError('source frames must increase strictly within an episode')
        if not (config and config.get('selection')) and np.any(np.diff(source_indices) != 1):
            raise ValueError('unfiltered export skipped source frames')
        expected_times = audit[0]['source_grid_start_ns'] + source_indices*1_000_000_000//fps
        if not np.array_equal(bag_times,expected_times):
            raise ValueError('source timestamps do not match original bag grid')
        if not np.allclose(table['timestamp'].to_numpy(),np.arange(count)/fps,rtol=0,atol=1e-4):
            raise ValueError('nonuniform LeRobot timestamps')
        with gzip.open(archive_root/'samples'/f'episode_{episode:06d}.jsonl.gz','rt') as records:
            payloads = {r['record_index']:r for line in records if (r:=json.loads(line))}
            record_ids = set(payloads)
        for name in audit[0]['sources']:
            array = np.array([r['sources'][name] for r in audit],dtype=np.int64)
            present = array[:,0] == 1
            ids = array[:,4]
            if not set(ids[present]) <= record_ids:
                raise ValueError(f'unresolved sampled-message pointers: {name}')
            if np.any(array[present,5] > bag_times[present]) or not np.array_equal(
                array[present,7],bag_times[present]-array[present,5]):
                raise ValueError(f'noncausal source sample or wrong sample age: {name}')
            repeated = np.r_[False, (ids[1:] == ids[:-1]) & present[1:]]
            if not np.array_equal(array[:,3],repeated.astype(np.int64)):
                raise ValueError(f'repetition flags do not match source identity: {name}')
            spec = config['sources'][name] if config else {}
            if spec.get('required') and (hands or not spec.get('requires_hands')):
                if not np.all(array[:,:3] == 1):
                    raise ValueError(f'required source missing/invalid/stale in exported frame: {name}')
        if config and (selection:=config.get('selection')):
            fields = [(selection['state_source'],'fsm_state',selection['states'])] + [
                (*field.split('.'),[False]) for field in selection['pause_fields']]
            for source,field,allowed in fields:
                max_age = round(config['sources'][source].get('max_age_s',config['max_age_s'])*1e9)
                for frame in audit:
                    meta = frame['sources'][source]
                    # Selection depends on the mode/pause field, not validity of
                    # unrelated pose components carried in the same message.
                    if not (meta[0] and meta[2] and 0 <= meta[7] <= max_age):
                        if source != selection['state_source'] and not config['sources'][source].get('required'):
                            continue
                        raise ValueError(f'unknown/stale selection source: {source}')
                    record = payloads[meta[4]]
                    if record['source'] != source:
                        raise ValueError(f'selection source identity mismatch: {source}')
                    value = record['payload'].get(field) if isinstance(record['payload'],dict) else None
                    if (source != selection['state_source'] and not config['sources'][source].get('required')
                            and type(value) is not bool):
                        continue
                    if not (state_allowed(value, allowed) if field == 'fsm_state' else value in allowed):
                        raise ValueError(f'nonfollowing/paused frame exported: {source}.{field}')
        for key,spec in expected_features.items():
            if spec['dtype'] != 'video':
                continue
            video = root/video_path(episode,key)
            actual_info = video_info(video)
            if (info['features'][key]['info'] != actual_info or actual_info['video.fps'] != fps
                    or actual_info['has_audio']):
                raise ValueError(f'video metadata mismatch: {key}')
            with av.open(str(video)) as stream:
                decoded = 0
                for frame in stream.decode(video=0):
                    if (frame.height,frame.width,3) != tuple(spec['shape']):
                        raise ValueError('video dimensions differ from schema')
                    if abs(float(frame.time)-decoded/fps) > 1e-4:
                        raise ValueError('video presentation time differs from output grid')
                    decoded += 1
                if decoded != count:
                    raise ValueError('video frame count differs from table')
        offset += count
    return dict(reopened=True,reader='pyarrow+pyav',format_version=FORMAT_VERSION,
        episodes=len(expected_counts),frames=sum(expected_counts),statistics_verified=True,
        all_video_frames_decoded=True,uniform_timestamps=True,source_pointers_resolved=True,
        causal_sampling=True,repetition_flags_verified=True,finite_values=True,exact_feature_set=True,
        selection_verified=bool(config and config.get('selection')),instruction_verified=True,
        required_sources_verified=bool(config))


class DirectEpisode:
    """Encode RGB directly while retaining LeRobot's pre-encoding image statistics."""

    def __init__(self, features, fps, frame_count, directory, video=None):
        self.video = video or {'crf': 18, 'gop': 2}
        self.features, self.fps, self.frame_count = features, fps, frame_count
        self.directory = directory
        self.stack = ExitStack()
        self.streams, self.videos, self.samples, self.image_stats = {}, {}, {}, {}
        self.buffer = {key:[] for key in features}
        self.tasks = []
        self.sampled = Counter(sample_indices(frame_count))

    def __enter__(self):
        self.directory.mkdir(parents=True,exist_ok=True)
        return self

    def __exit__(self, *exc):
        return self.stack.__exit__(*exc)

    def add_frame(self, output, task):
        import av
        index = len(self.tasks)
        for key,spec in self.features.items():
            value = output[key]
            if spec['dtype'] != 'video':
                self.buffer[key].append(value)
                continue
            if tuple(value.shape) != tuple(spec['shape']):
                raise ValueError(f'image dimensions changed for {key}: {value.shape} != {spec["shape"]}')
            if key not in self.streams:
                path = self.directory/f'video_{len(self.videos):03d}.mp4'
                container = self.stack.enter_context(av.open(str(path),'w'))
                stream = container.add_stream('h264', self.fps, options={
                    'g': str(self.video['gop']), 'crf': str(self.video['crf'])})
                stream.pix_fmt = 'yuv420p'
                stream.height,stream.width = value.shape[:2]
                stream.thread_count = 2
                self.streams[key] = (container,stream)
                self.videos[key] = path
                self.samples[key] = []
            container,stream = self.streams[key]
            for packet in stream.encode(av.VideoFrame.from_ndarray(value,format='rgb24')):
                container.mux(packet)
            if self.sampled[index]:
                sample = auto_downsample_height_width(np.transpose(value,(2,0,1))).copy()
                self.samples[key].extend([sample]*self.sampled[index])
        self.tasks.append(task)

    def save_episode(self):
        if len(self.tasks) != self.frame_count:
            raise ValueError('selected frame count changed during export')
        for container,stream in self.streams.values():
            for packet in stream.encode():
                container.mux(packet)
        self.stack.close()
        self.streams.clear()
        for key,values in self.samples.items():
            stats = get_feature_stats(np.stack(values),axis=(0,2,3),keepdims=True)
            self.image_stats[key] = {name:value if name == 'count' else np.squeeze(value/255.0,axis=0)
                for name,value in stats.items()}
        self.samples.clear()

    def publish(self, dataset):
        """Only the coordinator writes the shared tables and metadata."""
        if self.tasks != [dataset.instruction]*self.frame_count:
            raise ValueError('episode task instruction mismatch')
        values = {**self.buffer, 'frame_index': np.arange(self.frame_count),
            'timestamp': np.arange(self.frame_count)/self.fps}
        dataset.save_episode(values, self.videos, self.image_stats)


def bind_hand_velocities(config, mode, episodes):
    """Freeze optional speed channels before creating the dataset schema."""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    sources = {spec['topic']: (name.split('_')[0], spec['output'])
               for name, spec in resolved_sources(config, mode).items() if spec['adapter'] == 'hand_state'}
    speed = {}
    for episode in episodes:
        pending = set(sources)
        factory = DecoderFactory()
        for path in sorted((episode/'rosbag').glob('*.mcap')):
            if not pending:
                break
            with path.open('rb') as stream:
                for schema, channel, raw in make_reader(stream).iter_messages(topics=list(pending)):
                    if channel.topic not in pending:
                        continue
                    message = Sample(0, schema, channel, raw).decode(factory)
                    present = bool(len(message.joint_vel))
                    if speed.setdefault(channel.topic, present) != present:
                        raise ValueError(f'hand velocity availability changed: {channel.topic}')
                    pending.remove(channel.topic)
                    if not pending:
                        break
    position_only = [sources[t] for t, present in speed.items() if not present]
    config['layout']['position_only'] = sorted(side for side, _ in position_only)
    omit_fields(config, {prefix+'.joint_vel' for _, prefix in position_only})


def convert(raw_root, output, config, mode, repo_id, archive_output=None, *, instruction, workers=2,
            episode_names=None, progress=None, conversion_profile=None, verified_interrupted=None):
    instruction = validate_instruction(instruction)
    validate_dataset_name(Path(output).resolve().name)
    if type(workers) is not int or workers < 1:
        raise ValueError('workers must be a positive integer')
    raw_root,output = Path(raw_root).resolve(),Path(output).resolve()
    archive_output = (Path(archive_output) if archive_output is not None
        else output.with_name(output.name+'.archive')).resolve()
    paths = [raw_root,output,archive_output]
    for index,left in enumerate(paths):
        for right in paths[index+1:]:
            if left == right or left in right.parents or right in left.parents:
                raise ValueError('raw input, dataset and archive trees must not contain one another')
    for destination in (output,archive_output):
        if destination.exists():
            raise FileExistsError(f'refusing to overwrite {destination}')
    collection = json.loads((raw_root/'collection.json').read_text())
    # Only the locked workflow can supply the exact manifest it verified.
    interrupted = collection.get('phase') == 'collecting' and collection == verified_interrupted
    if collection.get('format') != 'raw_ros_episodes_v2' or (
            not interrupted and collection.get('phase') not in ('finished', 'done', 'stopped')):
        raise ValueError('a finished raw_ros_episodes_v2 collection is required')
    profile = collection['profile']
    config = bind_recording(config, profile, mode)
    layout = config.get('layout', LEGACY)
    episodes = []
    for relative in selected_paths(collection, episode_names):
        episode = (raw_root/relative).resolve()
        if raw_root not in episode.parents or episode in episodes:
            raise ValueError('invalid/duplicate episode path')
        session = json.loads((episode/'session.json').read_text())
        if not session.get('bag_closed'):
            raise ValueError(f'bag is not closed: {episode}')
        episodes.append(episode)
    if not episodes:
        raise ValueError('collection contains no saved episodes')
    declared = collection['profile']['topics']
    expected_state = resolved_sources(config,mode).get('body_state',{}).get('topic')
    if expected_state not in declared:
        raise ValueError(f'--mode {mode} does not match recorded body-state topic')
    hands = any('/hand/' in topic and topic.endswith('/state') for topic in declared)
    if hands and 'layout' in config:
        bind_hand_velocities(config, mode, episodes)
    plans = []
    for i, episode in enumerate(episodes):
        if progress:
            progress('selecting', i)
        print(f'Selecting frames from {episode}',flush=True)
        plans.append(plan_episode(episode/'rosbag',config,mode,hands))
    if not any(plan['selected_frames'] for plan in plans):
        raise ValueError('no eligible frames: check FSM/pause and required source validity/freshness')
    config, image_shapes, omitted_cameras = bind_cameras(config, mode, plans)
    features = build_features(config,image_shapes)
    temporary = output.with_name('.'+output.name+'.'+uuid.uuid4().hex+'.tmp')
    temporary.parent.mkdir(parents=True,exist_ok=True)
    archive_temporary = archive_output.with_name('.'+archive_output.name+'.'+uuid.uuid4().hex+'.tmp')
    archive_published = False
    try:
        dataset = DatasetWriter(temporary, features, config['fps'], instruction, robot_type=layout['robot'])
        dump(archive_temporary/'conversion_config.json',config)
        dump(archive_temporary/'feature_contract.json',dict(
            body_joint_names=layout['joint_names'], hand_joint_names=layout['hand_joints'],
            robot=layout['robot'], asset=layout.get('asset'), hand_id=layout.get('hand_id'),
            human_joint_names=HUMAN_NAMES,outputs=output_layout(config),
            component_names={key:spec['names'] for key,spec in features.items() if spec['dtype'] != 'video'},
            source_metadata_columns=SOURCE_META,
            quality='conversion_report.episodes[].quality_frame_ranges; half-open [start,stop) frame ranges',
            coordinates=dict(robot_joints='radians, canonical named order',
                robot_joint_velocities='radians/second',robot_root='Z-up metres, quaternion WXYZ',
                human_body='recorded aligned xyz+xyzw, Z-up metres; no pose transformation',
                human_hands='recorded parent-local rot6d arrays; no additional conversion'),
            placeholders='zero numerics / black RGB for individual gaps only; see conversion_report.json',
            human_precision='float64 preserves recorded float64 body poses and float32 hand values',
            string_and_variable_length_fields='complete selected payloads in samples JSONL; other topics remain in original bags'))
        reports, jobs = [], []
        episode_index = 0
        for episode,plan in zip(episodes,plans):
            jobs.append((episode,plan,episode_index))
            episode_index += len(plan['segments'])

        cancelled = threading.Event()

        def prepare_bag(job):
            episode,plan,start_index = job
            prepared = []
            for offset,ranges in enumerate(plan['segments']):
                if cancelled.is_set():
                    raise KeyboardInterrupt
                index = start_index+offset
                count = sum(stop-start for start,stop in ranges)
                print(f'Converting {episode}, source frame ranges {ranges}',flush=True)
                with DirectEpisode(features,config['fps'],count,archive_temporary/'.encoded'/str(index),
                                   video=config.get('video')) as writer:
                    report = export_episode(writer,episode/'rosbag',config,mode,hands,
                        archive_temporary,index,source_frame_ranges=ranges,instruction=instruction,
                        image_shapes=image_shapes,cancelled=cancelled)
                prepared.append((writer,report))
            return prepared

        with ThreadPoolExecutor(max_workers=workers) as pool:
            try:
                if progress:
                    progress('encoding', 0)
                for completed, prepared in enumerate(pool.map(prepare_bag,jobs), 1):
                    for writer,episode_report in prepared:
                        writer.publish(dataset)
                        reports.append(episode_report)
                        print(f'Saved episode {len(reports)}/{episode_index}',flush=True)
                    if progress:
                        progress('encoding', completed)
            except BaseException:
                # Set this before the executor's __exit__ waits for workers.
                cancelled.set()
                pool.shutdown(wait=True,cancel_futures=True)
                raise
        shutil.rmtree(archive_temporary/'.encoded')
        if progress:
            progress('validating', len(episodes))
        validation = validate_dataset(temporary,repo_id,features,[r['frames'] for r in reports],archive_temporary,config,instruction=instruction,hands=hands)
        # Reference and fingerprint original files without duplicating the collection.
        # Excluded episodes should not require reading or hashing their MCAP payloads.
        included = set(episodes)
        def in_scope(path):
            parts = path.relative_to(raw_root).parts
            return len(parts) < 2 or parts[0] != 'episodes' or raw_root/'episodes'/parts[1] in included
        manifest = [dict(path=str(source.relative_to(raw_root)),bytes=source.stat().st_size,
            sha256=sha256(source)) for source in sorted(raw_root.rglob('*')) if in_scope(source) and source.is_file()]
        dump(archive_temporary/'raw_manifest.json',manifest)
        report = dict(schema=config['schema'],layout=config.get('layout'),lerobot_format_version=FORMAT_VERSION,writer='pyarrow+pyav',mode=mode,has_hands=hands,instruction=instruction,
            converter_sha256={p.name:sha256(p) for p in Path(__file__).parent.glob('lerobot_*.py')},
            conversion_profile=conversion_profile, source_episodes=[e.name for e in episodes],
            raw_root=str(raw_root),fps=config['fps'],episodes=reports,validation=validation,
            selection=config.get('selection'),selection_audit=plans,omitted_cameras=omitted_cameras,
            dataset_root=str(output),archive_root=str(archive_output),
            raw_storage='original source collection; not copied',raw_manifest='raw_manifest.json',
            semantics=dict(clock='bag receive Unix nanoseconds',sampling='previous, repeats retained',
                missing_numeric='optional/hardware-absent fields: zero; required sources excluded',
                missing_image='omitted_cameras lists output episode indices without usable images; isolated optional gaps are black',
                stale='required sources excluded; optional feature values held and reported',
                quality_filter='required sources must be present, valid and fresh; quality gaps split episodes',
                fsm=('configured states only; pause frames removed within episodes; mode changes split episodes'
                     if config.get('selection') else 'all states and pauses retained'),
                samples='samples/episode_*.jsonl.gz; record_index references full MCAP message order',
                human='recorded body poses + left hand rot6d + right hand rot6d; concatenation only'))
        dump(archive_temporary/'conversion_report.json',report)
        archive_temporary.rename(archive_output)
        archive_published = True
        temporary.rename(output)
        return report
    except BaseException:
        shutil.rmtree(temporary,ignore_errors=True)
        shutil.rmtree(archive_temporary,ignore_errors=True)
        if archive_published:
            shutil.rmtree(archive_output,ignore_errors=True)
        raise
