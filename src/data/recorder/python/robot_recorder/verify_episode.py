"""Read-only MCAP structure and topic coverage check for a saved raw episode."""
from collections import Counter
import json
from pathlib import Path
import re
import sys

from mcap.records import Channel, Message, Schema
from mcap.stream_reader import StreamReader
import yaml


def _file(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError(f'缺少文件或不允许符号链接 · {path.name}')
    return path


def _read_part(path, topics, counts, mismatches):
    schemas, channels = {}, {}
    with _file(path).open('rb') as stream:
        for record in StreamReader(stream, validate_crcs=True).records:
            if isinstance(record, Schema):
                schemas[record.id] = record.name
            elif isinstance(record, Channel):
                channels[record.id] = record
            elif isinstance(record, Message):
                channel = channels[record.channel_id]
                topic = channel.topic
                counts[topic] += 1
                if topic in topics and (schemas.get(channel.schema_id) != topics[topic]['type']
                                        or channel.message_encoding != 'cdr' or len(record.data) < 4):
                    mismatches.add(topic)


def verify_episode(root, name, start_id):
    root = Path(root)
    if not re.fullmatch(r'episode_[0-9]{6}', name) or not re.fullmatch(r'[1-9][0-9]{0,18}', start_id):
        raise ValueError('无效的片段标识')
    episode = root/'episodes'/name
    bag = episode/'rosbag'
    if bag.resolve() != bag or '.deleted-episodes' in root.parts:
        raise ValueError('无效的片段目录')
    manifest = _file(root/'collection.json')
    session = _file(episode/'session.json')

    def selection():
        collection = json.loads(manifest.read_text())
        report = json.loads(session.read_text())
        if (collection.get('format') != 'raw_ros_episodes_v2'
                or (f'episodes/{name}' not in collection['episodes'] and name not in collection['episodes'])
                or str(report.get('start_unix_ns')) != start_id
                or report.get('episode_index') != int(name[8:]) or report.get('bag_closed') is not True):
            raise ValueError('片段未关闭或已变更，请刷新片段库')
        return collection['profile']['topics']

    topics = selection()
    if not topics or any(type(spec.get('required')) is not bool or not spec.get('type')
                         for spec in topics.values()):
        raise ValueError('采集记录缺少有效的话题配置')
    metadata = yaml.safe_load(_file(bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    files = sorted(bag.glob('*.mcap'))
    if not files or [p.name for p in files] != sorted(metadata['relative_file_paths']):
        raise ValueError('MCAP 文件缺失或与录制清单不符')
    counts, mismatches = Counter(), set()
    for part in files:
        _read_part(part, topics, counts, mismatches)
    expected = {item['topic_metadata']['name']: item['message_count']
                for item in (metadata['topics_with_message_count'] or []) if item['message_count']}
    if sum(counts.values()) != metadata['message_count'] or dict(counts) != expected:
        raise ValueError('MCAP 消息计数与录制清单不符')
    if not counts and not any(spec['required'] for spec in topics.values()):
        raise ValueError('MCAP 没有消息')
    if selection() != topics:
        raise ValueError('校验期间采集配置已变更，请重试')
    missing = [topic for topic in topics if not counts[topic]]
    required = [topic for topic in missing if topics[topic]['required']]
    optional = [topic for topic in missing if not topics[topic]['required']]
    return dict(name=name, start_id=start_id, passed=not required and not mismatches,
                missing_required=required, missing_optional=optional,
                mismatched=sorted(mismatches), counts=dict(counts))


def check_interrupted(root, collection, *, verify_bags):
    """Caller holds the recorder's directory lock. Never adopt unlisted attempts."""
    root = Path(root)
    episodes = root/'episodes'
    listed = collection.get('episodes')
    if (collection.get('format') != 'raw_ros_episodes_v2' or collection.get('phase') != 'collecting'
            or not isinstance(listed, list) or not listed or collection.get('saved_count') != len(listed)
            or not all(isinstance(p, str) and re.fullmatch(r'episodes/episode_[0-9]{6}', p) for p in listed)
            or len(set(listed)) != len(listed) or episodes.is_symlink() or not episodes.is_dir()
            or sorted(listed) != sorted('episodes/'+p.name for p in episodes.iterdir())):
        raise ValueError('采集清单与片段目录不一致，或存在未完成的录制段')
    for relative in listed:
        episode = root/relative
        if episode.is_symlink() or (episode/'rosbag').is_symlink():
            raise ValueError('无效的片段目录')
        report = json.loads(_file(episode/'session.json').read_text())
        if report.get('phase') != 'saved' or report.get('bag_closed') is not True:
            raise ValueError(f'片段尚未完整保存 · {episode.name}')
        if verify_bags:
            result = verify_episode(root, episode.name, str(report['start_unix_ns']))
            if not result['passed'] or not result['counts']:
                raise ValueError(f'片段校验失败 · {episode.name}')
    if json.loads(_file(root/'collection.json').read_text()) != collection:
        raise ValueError('校验期间采集清单已变化')


if __name__ == '__main__':
    try:
        print(json.dumps(verify_episode(*sys.argv[1:]), ensure_ascii=False))
    except Exception as exc:
        sys.exit(f'无法校验片段 · {type(exc).__name__} · {exc}')
