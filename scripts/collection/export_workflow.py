"""Convert a finished collection locally, retaining the original MCAP files."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import re

import yaml
import robot_dataset_tools

from scripts.robot import data_config_path
from scripts.collection.conversion_profiles import DEFAULT, read_profile
from scripts.collection.export_support import atomic_json, locked_source, read_json, source_snapshot
from robot_dataset_tools.lerobot_layout import body_topics
from robot_dataset_tools.lerobot_task import validate_instruction, validate_dataset_name, selected_paths


def collection_export_config(root, collection):
    # Recordings before the robot identity field used the legacy G1 layout.
    profile = collection.get('profile', {})
    robot = profile.get('robot')
    if robot is None and not profile.get('platform') and 'robot' not in profile:
        robot = 'g1'
    if not isinstance(robot, str) or not re.fullmatch('[a-z][a-z0-9_]{0,63}', robot):
        raise ValueError('采集记录缺少有效的机器人 ID')
    path = data_config_path(root, robot, 'export.yaml')
    if not path.is_file():
        raise ValueError(f'机型 {robot} 缺少导出配置 {path}')
    return path


def validate_raw(source, root, episode_names=None):
    source = Path(source).expanduser()
    if source.is_symlink():
        raise ValueError('请选择实际采集目录，不能使用符号链接')
    source = source.resolve(strict=True)
    collection = read_json(source/'collection.json', {})
    if collection.get('format') != 'raw_ros_episodes_v2' or collection.get('phase') not in ('finished', 'done', 'stopped', 'collecting'):
        raise ValueError('请选择已结束的采集目录；先结束采集并等待收尾完成')
    if collection['phase'] == 'collecting':
        # Both CLI preflight and the actual job hold the recorder lock. Keep
        # preflight bounded; stream all MCAPs only in the background job.
        from robot_recorder.verify_episode import check_interrupted
        check_interrupted(source, collection, verify_bags=False)
    episodes = selected_paths(collection, episode_names)
    if any((source/'episodes').glob('.episode_*')):
        raise ValueError('存在未完成的录制段，请先处理后再转换')
    for relative in episodes:
        episode = source/relative
        if not read_json(episode/'session.json', {}).get('bag_closed') or not any((episode/'rosbag').glob('*.mcap')):
            raise ValueError(f'Episode 尚未完整保存：{relative}')
    topics = collection.get('profile', {}).get('topics', {})
    # Read the same channel mapping the converter will use. Guessing by
    # vendor or accepting an ambiguous bag can dispatch the wrong adapter.
    export_config = collection_export_config(root, collection)
    config = yaml.safe_load(export_config.read_text())
    state_topics = body_topics(config, collection['profile'])
    modes = [mode for mode in ('real', 'sim') if state_topics.get(mode) in topics]
    if len(modes) != 1:
        raise ValueError('采集数据必须匹配唯一的真机或仿真状态话题，请核对导出配置')
    mode = modes[0]
    return source, mode, collection, export_config


def prepare_job(root, source, dataset_name, *, instruction=None, output_dir=None,
                profile=DEFAULT, episode_names=None, prompt=None):
    root = Path(root)
    preset = read_profile(root, profile)
    source, mode, collection, export_config = validate_raw(source, root, episode_names)
    selected = [Path(path).name for path in selected_paths(collection, episode_names)]
    from robot_dataset_tools.lerobot_config import load_config
    load_config(export_config, preset['settings'])
    if 'export_task' in collection:
        task = collection['export_task']
        if (not isinstance(task, dict) or task.get('dataset_name') != source.name
                or dataset_name not in (None, source.name)):
            raise ValueError('任务名或指令与原始采集记录不一致')
        recorded = validate_instruction(task.get('instruction'))
        if instruction is not None and validate_instruction(instruction) != recorded:
            raise ValueError('任务指令与原始采集记录不一致')
        dataset_name, instruction = source.name, recorded
    name = validate_dataset_name(dataset_name)
    instruction = validate_instruction(instruction if prompt is None else prompt)
    data = root / 'data/teleoperation_data'
    default_dir = data/'lerobot'
    parent = Path(output_dir).expanduser().resolve() if output_dir is not None else default_dir
    custom = parent != default_dir.resolve()
    if custom:
        if not parent.is_dir() or not os.access(parent, os.W_OK | os.X_OK):
            raise ValueError('请选择已存在且可写的目标目录')
        if any((p/'collection.json').exists() for p in (parent, *parent.parents)):
            raise ValueError('目标目录不能位于原始采集任务内')
    dataset = parent/name
    archive = parent/(name+'.archive') if custom else data/'lerobot_archives'/name
    fingerprint = dict(source=str(source), mode=mode, name=name, instruction=instruction,
        raw_files=source_snapshot(source), profile=profile, preset=preset, episodes=selected,
        config_sha256=hashlib.sha256(export_config.read_bytes()).hexdigest(),
        converter_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(Path(robot_dataset_tools.__file__).parent.glob('lerobot_*.py'))})
    # Keep existing default receipts usable, but isolate retries in different folders.
    if custom:
        fingerprint['output_dir'] = str(parent)
    key = hashlib.sha256(json.dumps(fingerprint, sort_keys=True).encode()).hexdigest()[:20]
    job = data/'exports'/f'{name}-{key}'
    for dest in (dataset, archive, job):
        path = dest.resolve()
        if source == path or source in path.parents or path in source.parents or dest.is_symlink():
            raise ValueError('原始采集目录与转换目录必须相互独立')
    return dict(source=str(source), mode=mode, name=name, instruction=instruction, export_config=str(export_config),
                profile=profile, episodes=selected, settings=preset['settings'], workers=preset['workers'],
                job=str(job), dataset=str(dataset), archive=str(archive))


def run_workflow(root, source, dataset_name, *, instruction=None, output_dir=None, expected_job=None,
                 workers=None, profile=DEFAULT, episode_names=None, prompt=None):
    if workers is not None and (type(workers) is not int or not 1 <= workers <= 32):
        raise ValueError('workers must be between 1 and 32')
    with locked_source(source):
        plan = prepare_job(root, source, dataset_name, instruction=instruction, output_dir=output_dir,
                           profile=profile, episode_names=episode_names, prompt=prompt)
        job = Path(plan['job'])
        if expected_job is not None and job != Path(expected_job):
            raise ValueError('采集数据或转换配置已变化，请重新启动转换任务')
        dataset, archive = Path(plan['dataset']), Path(plan['archive'])
        status = job/'status.json'
        previous = read_json(status, {})
        if previous.get('phase') == 'done' and dataset.is_dir() and (archive/'conversion_report.json').is_file():
            return previous
        state = dict(name=plan['name'], dataset=str(dataset), archive=str(archive), profile=profile,
                     total=len(plan['episodes']), phase='converting')

        def progress(stage, completed):
            state.update(stage=stage, completed=completed)
            atomic_json(status, state)

        progress('selecting', 0)
        try:
            from robot_dataset_tools.lerobot_config import load_config
            from robot_dataset_tools.lerobot_convert import convert
            if dataset.exists() or archive.exists():
                raise FileExistsError('本机已有同名转换结果，未覆盖。请核对数据集和转换报告目录')
            config = load_config(Path(plan['export_config']), plan['settings'])
            manifest = read_json(Path(plan['source'])/'collection.json', {})
            if manifest.get('phase') == 'collecting':
                from robot_recorder.verify_episode import check_interrupted
                check_interrupted(Path(plan['source']), manifest, verify_bags=True)
            report = convert(Path(plan['source']), dataset, config, plan['mode'],
                             'local/'+plan['name'], archive,
                             verified_interrupted=manifest if manifest.get('phase') == 'collecting' else None,
                             instruction=plan['instruction'], workers=workers or plan['workers'],
                             episode_names=plan['episodes'], conversion_profile=profile, progress=progress)
            state.update(phase='done', validation=report['validation'])
            atomic_json(status, state)
            return state
        except BaseException as exc:
            phase = 'stopped' if isinstance(exc, KeyboardInterrupt) else 'failed'
            atomic_json(status, dict(state, phase=phase, error=str(exc)))
            raise
