"""Write the LeRobot v2.1 file format without the training SDK or Torch.

Only the numeric vectors and RGB videos used by compact datasets are supported.
Parquet carries Hugging Face feature metadata so existing readers retain the
same scalar/vector types. Image statistics use the v2.1 sampling convention.
"""
from copy import deepcopy
import json
from pathlib import Path

import numpy as np


FORMAT_VERSION = 'v2.1'
CHUNK_SIZE = 1000
DATA_PATH = 'data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet'
VIDEO_PATH = 'videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4'
DEFAULT_FEATURES = {
    key: dict(dtype=dtype, shape=(1,), names=None) for key, dtype in (
        ('timestamp', 'float32'), ('frame_index', 'int64'),
        ('episode_index', 'int64'), ('index', 'int64'), ('task_index', 'int64'))
}


def data_path(episode):
    return DATA_PATH.format(episode_chunk=episode//CHUNK_SIZE, episode_index=episode)


def video_path(episode, key):
    return VIDEO_PATH.format(episode_chunk=episode//CHUNK_SIZE, episode_index=episode, video_key=key)


def write_json(path, value, *, append=False):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a' if append else 'w', encoding='utf8') as stream:
        stream.write(json.dumps(value, allow_nan=False, ensure_ascii=False,
            default=lambda array: array.tolist())+'\n')


def read_jsonlines(path):
    return [json.loads(line) for line in path.read_text(encoding='utf8').splitlines()]


def sample_indices(count):
    samples = max(min(100, count), min(int(count**0.75), 10_000))
    return np.rint(np.linspace(0, count-1, samples)).astype(int).tolist()


def auto_downsample_height_width(image):
    largest = max(image.shape[1:])
    stride = max(1, largest//150) if largest >= 300 else 1
    return image[:, ::stride, ::stride]


def get_feature_stats(array, axis=0, keepdims=False):
    return dict(min=array.min(axis=axis, keepdims=keepdims),
        max=array.max(axis=axis, keepdims=keepdims),
        mean=array.mean(axis=axis, keepdims=keepdims),
        std=array.std(axis=axis, keepdims=keepdims), count=np.array([len(array)]))


def video_info(path):
    import av
    with av.open(str(path)) as container:
        stream = container.streams.video[0]
        return {'video.height': stream.height, 'video.width': stream.width,
            'video.codec': stream.codec.canonical_name, 'video.pix_fmt': stream.pix_fmt,
            'video.is_depth_map': False, 'video.fps': int(stream.base_rate),
            'video.channels': 3, 'has_audio': bool(container.streams.audio)}


def parquet_schema(features):
    import pyarrow as pa
    fields, hf_features = [], {}
    for key, spec in features.items():
        if spec['dtype'] == 'video':
            continue
        scalar = pa.from_numpy_dtype(np.dtype(spec['dtype']))
        hf = dict(dtype=spec['dtype'], _type='Value')
        if tuple(spec['shape']) == (1,):
            fields.append(pa.field(key, scalar))
            hf_features[key] = hf
        else:
            size, = spec['shape']
            fields.append(pa.field(key, pa.list_(scalar, size)))
            hf_features[key] = dict(feature=hf, length=size, _type='Sequence')
    return pa.schema(fields, metadata={b'huggingface': json.dumps(
        dict(info=dict(features=hf_features))).encode()})


class DatasetWriter:
    """The coordinator writes one table and metadata record per completed episode."""

    def __init__(self, root, features, fps, instruction, *, robot_type):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=False)
        self.features = {**deepcopy(features), **deepcopy(DEFAULT_FEATURES)}
        self.instruction, self.fps = instruction, fps
        self.num_episodes = self.num_frames = 0
        self.schema = parquet_schema(self.features)
        self.info = dict(codebase_version=FORMAT_VERSION, robot_type=robot_type,
            total_episodes=0, total_frames=0, total_tasks=1, total_videos=0,
            total_chunks=0, chunks_size=CHUNK_SIZE, fps=fps, splits={},
            data_path=DATA_PATH, video_path=VIDEO_PATH if any(
                s['dtype'] == 'video' for s in features.values()) else None,
            features=self.features)
        write_json(self.root/'meta/tasks.jsonl', dict(task_index=0, task=instruction))

    def save_episode(self, values, videos, image_stats):
        import pyarrow as pa
        import pyarrow.parquet as pq
        episode = self.num_episodes
        count = len(values['timestamp'])
        values = {**values, 'index': np.arange(self.num_frames, self.num_frames+count),
            'episode_index': np.full(count, episode, dtype=np.int64),
            'task_index': np.zeros(count, dtype=np.int64)}
        arrays, stats = [], {}
        for field in self.schema:
            key = field.name
            value = np.asarray(values[key])
            shape = tuple(self.features[key]['shape'])
            if value.shape != (count, *shape) and not (shape == (1,) and value.shape == (count,)):
                raise ValueError(f'wrong frame shape: {key}: {value.shape}')
            if not count or not np.isfinite(value).all():
                raise ValueError(f'empty/nonfinite episode: {key}')
            if shape == (1,):
                value = value.reshape(count)
                array = pa.array(value, type=field.type)
            else:
                flat = pa.array(value.reshape(-1), type=field.type.value_type)
                array = pa.FixedSizeListArray.from_arrays(flat, shape[0])
            arrays.append(array)
            stats[key] = get_feature_stats(value, keepdims=value.ndim == 1)
        target = self.root/data_path(episode)
        target.parent.mkdir(parents=True, exist_ok=True)
        pq.write_table(pa.Table.from_arrays(arrays, schema=self.schema), target)
        expected_videos = {k for k, s in self.features.items() if s['dtype'] == 'video'}
        if set(videos) != expected_videos or set(image_stats) != expected_videos:
            raise ValueError('missing/unexpected episode videos or image statistics')
        for key, source in videos.items():
            destination = self.root/video_path(episode, key)
            destination.parent.mkdir(parents=True, exist_ok=True)
            source.replace(destination)
            info = video_info(destination)
            if episode and self.features[key]['info'] != info:
                raise ValueError(f'video encoding changed between episodes: {key}')
            self.features[key]['info'] = info
        stats.update(image_stats)
        write_json(self.root/'meta/episodes.jsonl', dict(episode_index=episode,
            tasks=[self.instruction], length=count), append=True)
        write_json(self.root/'meta/episodes_stats.jsonl', dict(episode_index=episode,
            stats=stats), append=True)
        self.num_episodes += 1
        self.num_frames += count
        self.info.update(total_episodes=self.num_episodes, total_frames=self.num_frames,
            total_videos=self.num_episodes*len(videos),
            total_chunks=(self.num_episodes+CHUNK_SIZE-1)//CHUNK_SIZE,
            splits={'train': f'0:{self.num_episodes}'})
        write_json(self.root/'meta/info.json', self.info)
