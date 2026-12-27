"""Read-only compact LeRobot episodes and frame-exact video decoding. No ROS/physics."""
from bisect import bisect_right
from collections import OrderedDict
import json
from pathlib import Path

import av
import numpy as np
import pyarrow.parquet as pq

from robot_dataset_tools.lerobot_layout import display_hands, legacy_layout


FIXED_FEATURES = {'observation.human': 348,
            'recording.paused': 1}
VIDEO = 'observation.images.head_rgb'


class VideoFrames:
    """Sequential decoder with a small cache; random seeks use video presentation time."""
    def __init__(self, path, fps, capacity=12):
        self.container = av.open(str(path))
        self.stream = self.container.streams.video[0]
        self.fps, self.capacity = fps, capacity
        self.cache = OrderedDict()
        self.iterator = iter(self.container.decode(self.stream))
        self.last = -1

    def get(self, index):
        if index in self.cache:
            self.cache.move_to_end(index)
            return self.cache[index]
        if index <= self.last or index > self.last + self.capacity:
            pts = int((index / self.fps) / float(self.stream.time_base))
            self.container.seek(pts, stream=self.stream, backward=True, any_frame=False)
            self.iterator = iter(self.container.decode(self.stream))
            self.last = -1
        for frame in self.iterator:
            if frame.pts is None:
                raise ValueError('Video frame has no presentation timestamp')
            seconds = float(frame.pts * frame.time_base)
            number = round(seconds * self.fps)
            if abs(seconds - number / self.fps) > 1e-4:
                raise ValueError('Video timestamps do not match the dataset frame grid')
            self.last = number
            # Decode RGB only for nearby frames, never buffer an entire episode.
            if index - 2 <= number <= index:
                self.cache[number] = frame.to_ndarray(format='rgb24')
                while len(self.cache) > self.capacity:
                    self.cache.popitem(last=False)
            if number == index:
                return self.cache[index]
            if number > index:
                break
        raise ValueError(f'Video has no frame {index}; refusing to show a different timestamp')

    def close(self):
        self.container.close()


class DatasetReader:
    def __init__(self, root, archive=None):
        self.root = Path(root).resolve()
        self.info = json.loads((self.root / 'meta/info.json').read_text())
        self.features = self.info['features']
        self.sizes = FIXED_FEATURES.copy()
        for key in ('action', 'observation.state'):
            shape = self.features.get(key, {}).get('shape', ())
            if len(shape) != 1 or type(shape[0]) is not int or shape[0] < 1:
                raise ValueError(f'Invalid compact dataset feature {key}')
            self.sizes[key] = shape[0]
        for key, size in self.sizes.items():
            if key == 'observation.human' and key not in self.features:
                continue
            if tuple(self.features.get(key, {}).get('shape', ())) != (size,):
                raise ValueError(f'Expected compact dataset feature {key}[{size}]')
        if self.features.get(VIDEO, {}).get('dtype') != 'video':
            raise ValueError(f'Missing video feature {VIDEO}')
        self.fps = float(self.info['fps'])
        if not np.isfinite(self.fps) or self.fps <= 0:
            raise ValueError('Invalid dataset FPS')
        self.episodes = [json.loads(line) for line in
                         (self.root / 'meta/episodes.jsonl').read_text().splitlines() if line]
        if not self.episodes:
            raise ValueError('Dataset has no episodes')
        self.names = {key: {name: i for i, name in enumerate(self.features[key]['names'])}
                      for key in self.sizes if key != 'recording.paused' and key in self.features}
        if any(len(names) != self.sizes[key] for key, names in self.names.items()):
            raise ValueError('Component names must be unique and match feature dimensions')
        self.report = None
        candidates = [Path(archive)] if archive else [
            self.root.parent.parent / 'lerobot_archives' / self.root.name,
            self.root.with_name(self.root.name + '.archive')]
        self.archive = next((p for p in candidates if (p / 'conversion_report.json').is_file()), None)
        if archive and self.archive is None:
            raise FileNotFoundError(f'No conversion_report.json in {archive}')
        if self.archive:
            self.report = json.loads((self.archive / 'conversion_report.json').read_text())
            if (self.report['fps'] != self.fps or len(self.report['episodes']) != len(self.episodes)
                    or any(r['frames'] != e['length'] for r, e in zip(self.report['episodes'], self.episodes))):
                raise ValueError('Quality report does not match dataset episodes/FPS')
        self.has_hands = self.report.get('has_hands', True) if self.report else True
        self.layout = self.report.get('layout') if self.report else None
        if self.layout is None:
            self.layout = legacy_layout()
            if self.info.get('robot_type') != self.layout['robot']:
                raise ValueError('Playback requires the matching conversion archive')
            if not self.has_hands:
                self.layout['hand_joints'] = {}
        if self.layout['robot'] != self.info['robot_type']:
            raise ValueError('Archive robot does not match dataset')
        self.layout = dict(self.layout, hand_joints=display_hands(self.layout))
        self.joints = list(self.layout['joint_names'])
        for side in ('left', 'right'):
            self.joints.extend(self.layout['hand_joints'].get(side, ()))
        self.episode = -1
        self.video = None
        self.arrays = {}
        self.load_episode(0)

    def path(self, template, episode):
        index = int(self.episodes[episode]['episode_index'])
        path = (self.root / template.format(episode_index=index,
                episode_chunk=index // self.info['chunks_size'], video_key=VIDEO)).resolve()
        if self.root not in path.parents:
            raise ValueError('Dataset file path escapes dataset directory')
        return path

    def load_episode(self, episode):
        if not 0 <= episode < len(self.episodes):
            raise IndexError(episode)
        table = pq.read_table(self.path(self.info['data_path'], episode))
        count = self.episodes[episode]['length']
        if table.num_rows != count:
            raise ValueError('Episode length differs from metadata')
        if (not np.array_equal(np.asarray(table['frame_index']), np.arange(count)) or
                not np.all(np.asarray(table['episode_index']) == self.episodes[episode]['episode_index'])):
            raise ValueError('Parquet frame/episode indices differ from metadata')
        arrays = {key: np.asarray(table[key].to_pylist()).reshape(count, size)
                  for key, size in self.sizes.items() if key in self.features}
        if any(not np.isfinite(a).all() for a in arrays.values()):
            raise ValueError('Nonfinite dataset values')
        if not np.isin(arrays['recording.paused'], [False, True]).all():
            raise ValueError('Invalid paused flag')
        times = np.asarray(table['timestamp'])
        if not np.allclose(times, np.arange(count) / self.fps, rtol=0, atol=1e-4):
            raise ValueError('Dataset timestamps are not a uniform frame grid')
        video_error = None
        try:
            video = VideoFrames(self.path(self.info['video_path'], episode), self.fps)
        except (OSError, ValueError, IndexError) as exc:
            video, video_error = None, str(exc)
        if self.video:
            self.video.close()
        self.video, self.arrays, self.episode, self.count = video, arrays, episode, count
        self.video_error = video_error
        self.quality = self.report['episodes'][episode].get('quality_frame_ranges', {}) if self.report else {}
        self.range_starts = {(field, kind): [a for a, b in ranges]
                             for field, flags in self.quality.items() for kind, ranges in flags.items()}
        self.anomalies = sorted({a for flags in self.quality.values() for ranges in flags.values()
                                 for a, b in ranges})

    def status(self, field, frame):
        if field not in self.quality:
            return 'unknown'
        for kind in ('missing', 'invalid', 'stale'):
            ranges = self.quality[field][kind]
            i = bisect_right(self.range_starts[field, kind], frame) - 1
            if i >= 0 and frame < ranges[i][1]:
                return kind
        return 'ok'

    def usable(self, fields, frame):
        return all(self.status(field, frame) not in ('missing', 'invalid') for field in fields)

    def next_anomaly(self, frame):
        i = bisect_right(self.anomalies, frame)
        return self.anomalies[i] if i < len(self.anomalies) else None

    def values(self, feature, frame, names):
        try:
            return self.arrays[feature][frame, [self.names[feature][n] for n in names]]
        except KeyError as exc:
            raise ValueError(f'Dataset lacks named component {feature}: {exc}') from exc

    def state_quaternion(self, frame):
        """Display-only tilt from local gravity; global heading is unobserved."""
        gravity = self.values('observation.state', frame, ['gravity.' + a for a in 'xyz'])
        norm = np.linalg.norm(gravity)
        if not self.usable(['robot.state.projected_gravity_b'], frame) or norm <= 1e-8:
            return np.array([1., 0., 0., 0.]), False
        x, y, z = gravity / norm
        # Shortest rotation from body gravity to world down.
        quaternion = np.array([1. - z, -y, x, 0.])
        if np.linalg.norm(quaternion) < 1e-8:
            quaternion = np.array([0., 1., 0., 0.])
        return quaternion / np.linalg.norm(quaternion), True

    def image(self, frame):
        if not 0 <= frame < self.count:
            raise IndexError(frame)
        if self.video is None:
            raise ValueError(f'Video unavailable: {self.video_error}')
        return self.video.get(frame)

    def close(self):
        if self.video:
            self.video.close()
