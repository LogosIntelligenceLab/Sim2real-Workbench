"""Offline MCAP export, corruption checks and optional official-reader acceptance.

Run with the root .venv. --reference-python may point at a workstation Python
with lerobot==0.3.4; the exporter itself blocks training-library imports.
"""
import argparse
from copy import deepcopy
import importlib.abc
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[4]
for package in ('data/dataset_tools', 'core/common', 'core/description'):
    sys.path.insert(0, str(ROOT/'src'/package/'python'))


class BlockTrainingImports(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path, target=None):
        if fullname.split('.')[0] in {'torch', 'torchvision', 'lerobot', 'datasets'}:
            raise ImportError(f'export must not import {fullname}')


sys.meta_path.insert(0, BlockTrainingImports())

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from PIL import Image
from mcap_ros2.writer import Writer

from robot_dataset_tools.lerobot_adapters import HUMAN_NAMES
from robot_dataset_tools.lerobot_config import build_features, load_config
from robot_dataset_tools.lerobot_convert import convert, validate_dataset
from robot_dataset_tools.lerobot_format import data_path, sample_indices, video_path
from robot_dataset_tools.viewer_data import DatasetReader
from robot_description.hands import joint_names as hand_joint_names
from robot_description.motion_contracts import RPD_G1_JOINT_NAMES
from robot_common.rotations import quat_rotate


def fixture(root, faults=False, human=True, reference_hands=True, layout=None, speed=True, hardware=False,
            extra_camera=False):
    """Two captures: each contains a pause gap and a mode change."""
    robot = layout['robot'] if layout else 'g1'
    body = layout['joint_names'] if layout else list(RPD_G1_JOINT_NAMES)
    hands = layout['hand_joints'] if layout else {
        s: list(hand_joint_names(s+'_hand')) for s in ('left', 'right')}
    schemas = {
        '/sim/control/status': ('robot_interfaces/msg/ControlStatus',
            'string stream_id\nstring fsm_state\nbool policy_paused'),
        '/sim/robot/state': ('robot_interfaces/msg/RobotState',
            'string robot\nstring[] joint_names\nfloat32[] joint_pos\n'
            'float32[] joint_vel\nfloat32[4] root_quat_wxyz\n'
            'float32[3] base_ang_vel_b\nfloat32[3] projected_gravity_b'),
        '/robot/body': ('robot_interfaces/msg/HumanBodyReference',
            'string stream_id\nuint64 sequence\nuint64 sample_timestamp_ns\nbool paused\n'
            'string[24] joint_names\nfloat64[168] joint_poses\n'
            'float32[90] left_hand_rot6d_local\nfloat32[90] right_hand_rot6d_local\n'
            'bool left_hand_valid\nbool right_hand_valid'),
        '/sim/camera/head_rgb/image_raw/compressed': ('sensor_msgs/msg/CompressedImage',
            'string format\nuint8[] data'),
    }
    for side in hands:
        schemas[f'/sim/hand/{side}/state'] = ('robot_interfaces/msg/HandState',
            'string robot\nstring name\nstring source_kind\nbool motor_feedback_valid\n'
            'string[] joint_names\nfloat32[] joint_pos\nfloat32[] joint_vel')
    schemas['/robot/reference'] = ('robot_interfaces/msg/RobotReference',
        'uint32 schema_version\nstring asset\nstring stream_id\nuint64 sequence\n'
        'uint64 sample_timestamp_ns\nfloat32[] joint_pos\nfloat32[3] root_pos_w\n'
        'float32[4] root_quat_wxyz\nrobot_interfaces/EndEffectorReference[] hands\n'
        '================================================================================\n'
        'MSG: robot_interfaces/EndEffectorReference\n'
        'string name\nstring[] joint_names\nfloat32[] joint_pos\nbool valid')
    if extra_camera:
        schemas['/sim/extra'] = schemas['/sim/camera/head_rgb/image_raw/compressed']
    if hardware:
        schemas = {k.removeprefix('/sim'): v for k, v in schemas.items()}
    episodes = []
    for capture in range(2):
        relative = f'episodes/episode_{capture:06d}'
        episodes.append(relative)
        bag = root/relative/'rosbag'
        bag.mkdir(parents=True)
        (bag.parent/'session.json').write_text(json.dumps(dict(bag_closed=True)))
        with (bag/'rosbag_0.mcap').open('wb') as stream, Writer(stream) as writer:
            registered = {topic: writer.register_msgdef(*spec) for topic, spec in schemas.items()}
            for i in range(12):
                image = np.full((32, 48, 3), i*15+capture, dtype=np.uint8)
                png = io.BytesIO()
                Image.fromarray(image).save(png, format='PNG')
                messages = [
                    dict(stream_id='test', fsm_state='velocity' if i == 6 else 'mimiclite',
                        policy_paused=i == 2),
                    dict(robot=robot, joint_names=body,
                        joint_pos=[i/10+capture]*len(body), joint_vel=[-i/20]*len(body),
                        root_quat_wxyz=[0., 0., 0., 1.], base_ang_vel_b=[i+1., i+2., i+3.],
                        projected_gravity_b=[0., 0., -1.]),
                    dict(stream_id='body', sequence=i, sample_timestamp_ns=i,
                        paused=False, joint_names=list(HUMAN_NAMES),
                        joint_poses=[0.123456789012345+i/10]*168,
                        left_hand_rot6d_local=[0.1]*90, right_hand_rot6d_local=[0.2]*90,
                        left_hand_valid=True, right_hand_valid=True),
                    dict(format='png', data=png.getvalue()),
                ]
                for side, offset in (('left', 10), ('right', 20)):
                    if side not in hands:
                        continue
                    # Reverse named input order to exercise canonical hand ordering.
                    messages.append(dict(robot=robot, name=side+'_hand', source_kind='robot' if hardware else 'simulator',
                        motor_feedback_valid=layout is None,
                        joint_names=list(reversed(hands[side])),
                        joint_pos=list(reversed([offset+j+i/10 for j in range(len(hands[side]))])),
                        joint_vel=list(reversed([-offset-j-i/10 for j in range(len(hands[side]))])) if speed else []))
                messages.append(dict(schema_version=2, asset=layout['asset'] if layout else 'g1_29dof_revo2',
                    stream_id='body', sequence=i, sample_timestamp_ns=i,
                    joint_pos=[i/10+capture+.25]*len(body), root_pos_w=[0., 0., .8],
                    root_quat_wxyz=[0., 0., 0., 0.] if faults and i == 3 else [1., 0., 0., 0.],
                    hands=[dict(name=side+'_hand', joint_names=hands[side],
                        joint_pos=[offset+j+i/10 for j in range(len(hands[side]))], valid=True)
                        for side, offset in (('left', 10), ('right', 20)) if side in hands]))
                if not reference_hands:
                    messages[-1]['hands'] = []
                if extra_camera:
                    # Only the first capture has usable frames in both output segments.
                    usable = capture == 0 or i == 2 or i >= 7
                    messages.append(messages[3] if usable else dict(format='png', data=b'bad'))
                timestamp = 1_000_000_000+capture*10_000_000_000+i*100_000_000
                for (topic, schema), message in zip(registered.items(), messages):
                    if topic == '/robot/body' and not human:
                        continue
                    if faults and ((topic == '/robot/reference' and i == 0)
                            or (topic == '/sim/robot/state' and i == 4)
                            or (topic.endswith('/image_raw/compressed') and i in (5, 9))):
                        continue
                    writer.write_message(topic, schema, message, log_time=timestamp)
    (root/'collection.json').write_text(json.dumps(dict(format='raw_ros_episodes_v2',
        phase='finished', episodes=episodes, profile=dict(**(layout or {}), topics={
            topic: dict(type=spec[0]) for topic, spec in schemas.items()}))))


REFERENCE_READER = '''
import json, sys
import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset
root, counts = sys.argv[1], json.loads(sys.argv[2])
data = LeRobotDataset('local/test_20261024', root=root, video_backend='pyav')
assert data.num_episodes == len(counts) and data.num_frames == sum(counts)
assert data.meta.tasks == {0: '拿起杯子'}
offset = 0
for episode, count in enumerate(counts):
    assert data.meta.episodes[episode]['length'] == count
    for index in range(offset, offset+count):
        frame = data[index]
        assert int(frame['episode_index']) == episode
        for key, spec in data.features.items():
            if spec['dtype'] == 'video':
                assert tuple(frame[key].shape) == (3, 32, 48)
        assert frame['observation.human'].dtype.is_floating_point
        assert tuple(frame['observation.state'].shape) == (88,)
    offset += count
print('Official LeRobot reader: all episodes and video frames passed')
'''


class ExportTest(unittest.TestCase):
    reference_python = None

    @classmethod
    def setUpClass(cls):
        cls.temporary = tempfile.TemporaryDirectory(prefix='sim2real-export-')
        cls.directory = Path(cls.temporary.name)
        cls.raw = cls.directory/'raw'
        fixture(cls.raw)
        cls.config = load_config(ROOT/'configs/robots/g1/export.yaml')
        # Human pose is opt-in. Exercise the precision and zero-fill checks below
        # without changing the default robot training schema.
        cls.config['outputs']['observation.human'] = [
            'human.aligned.joint_poses', 'human.aligned.left_hand_rot6d_local',
            'human.aligned.right_hand_rot6d_local']
        cls.config['fps'] = 10
        cls.config['image_size'] = [32, 48]
        cls.output = cls.directory/'test_20261024'
        cls.report = convert(cls.raw, cls.output, cls.config, 'sim', 'local/test_20261024',
            instruction='拿起杯子', workers=2)
        cls.archive = cls.output.with_name(cls.output.name+'.archive')
        cls.features = build_features(json.loads((cls.archive/'conversion_config.json').read_text()))

    @classmethod
    def tearDownClass(cls):
        cls.temporary.cleanup()

    def validate(self):
        return validate_dataset(self.output, 'local/test_20261024', self.features,
            [5]*4, self.archive, self.config, instruction='拿起杯子')

    def test_optional_cameras_follow_selected_segments(self):
        self.assertEqual(set(self.report['omitted_cameras']), {'left_wrist_rgb', 'right_wrist_rgb'})
        self.assertEqual({k for k,v in self.features.items() if v['dtype'] == 'video'},
                         {'observation.images.head_rgb'})
        self.assertEqual(len(list(self.output.rglob('*.mp4'))), 4)
        raw = self.directory/'camera_raw'
        fixture(raw, extra_camera=True)
        config = deepcopy(self.config)
        config['sources']['left_wrist_rgb']['topics']['sim'] = '/sim/extra'
        config['sources']['left_wrist_rgb']['max_age_s'] = .05
        config['outputs']['observation.images.extra'] = config['outputs'].pop('observation.images.left_wrist_rgb')
        config['image_size'] = None
        mixed = self.directory/'mixed_20261226'
        report = convert(raw, mixed, config, 'sim', 'local/mixed_20261226', instruction='test')
        self.assertEqual(report['omitted_cameras']['left_wrist_rgb'], [2])
        self.assertEqual(len(list(mixed.rglob('*.mp4'))), 4)
        # Reusing the template for an explicit selection restores the extra camera.
        single = self.directory/'single_20261226'
        report = convert(raw, single, config, 'sim', 'local/single_20261226', instruction='test',
                         episode_names=['episode_000000'])
        self.assertEqual(report['omitted_cameras'], {'right_wrist_rgb': [0, 1]})
        features = json.loads((single/'meta/info.json').read_text())['features']
        self.assertEqual(features['observation.images.extra']['shape'], [32, 48, 3])
        self.assertEqual(len(list(single.rglob('*.mp4'))), 4)
        config['sources']['right_wrist_rgb']['required'] = True
        with self.assertRaisesRegex(ValueError, 'no eligible frames'):
            convert(raw, self.directory/'required_20261226', config, 'sim', 'local/required_20261226',
                    instruction='test')

    def test_all_optional_cameras_absent(self):
        config = deepcopy(self.config)
        config['sources']['head_rgb'].update(required=False, topics={'sim': '/absent', 'real': None})
        output = self.directory/'numeric_20261226'
        report = convert(self.raw, output, config, 'sim', 'local/numeric_20261226', instruction='test')
        self.assertEqual(len(report['omitted_cameras']), 3)
        self.assertFalse(list(output.rglob('*.mp4')))
        info = json.loads((output/'meta/info.json').read_text())
        self.assertEqual(info['total_videos'], 0)
        self.assertIsNone(info['video_path'])
        self.assertEqual(info['total_frames'], 20)

    def test_no_implicit_mapping_to_g1(self):
        raw = self.directory/'other_body'
        raw.mkdir()
        collection = json.loads((self.raw/'collection.json').read_text())
        collection['profile'].update(platform=True, robot='demo_bot',
            asset='demo_bot_2dof', joint_names=['hip', 'knee'])
        (raw/'collection.json').write_text(json.dumps(collection))
        output = self.directory/'other_20261024'
        with self.assertRaisesRegex(ValueError, 'hand topic'):
            convert(raw, output, self.config, 'sim', 'local/other_20261024', instruction='拿起杯子')
        self.assertFalse(output.exists())

    def test_platform_layouts(self):
        for tag, hands, speed, sizes in (
                ('bare', {}, False, (9, 10)),
                ('left', {'left': ['bend', 'spread']}, True, (11, 14)),
                ('asym', {'left': ['bend', 'spread'], 'right': ['grip']}, False, (12, 13)),
                ('paired', {'left': ['bend', 'spread'], 'right': ['bend', 'spread']}, True, (13, 18))):
            with self.subTest(tag=tag):
                raw, out = self.directory/(tag+'_raw'), self.directory/(tag+"_20261224")
                layout = dict(platform=True, robot='demo_bot', asset='demo_bot_'+tag,
                              joint_names=['hip', 'knee'], hand_joints=hands)
                if hands:
                    layout.update(hand_id=tag, hand_driver='two_axis')
                fixture(raw, layout=layout, speed=speed)
                report = convert(raw, out, self.config, 'sim', 'local/'+tag, instruction='测试')
                reader = DatasetReader(out)
                self.assertEqual(reader.info['robot_type'], 'demo_bot')
                self.assertEqual((reader.sizes['action'], reader.sizes['observation.state']), sizes)
                self.assertEqual(report['layout']['hand_joints'], hands)
                table = pq.read_table(out/data_path(0))
                if hands:
                    state = table['observation.state'][0].as_py()
                    self.assertEqual(state[10:12], [10., 11.])
                if tag == 'paired':
                    self.assertEqual(reader.joints[2:], ['left_bend', 'left_spread', 'right_bend', 'right_spread'])
                reader.close()
                self.assertNotIn('layout', self.config)

    def test_export_and_optional_reference_reader(self):
        self.assertEqual([r['frames'] for r in self.report['episodes']], [5]*4)
        self.assertTrue(self.report['validation']['selection_verified'])
        self.assertTrue(self.report['validation']['statistics_verified'])
        table = pq.read_table(self.output/data_path(0))
        # Paused frame 2 was removed; frame 6 splits the mode epoch.
        actual = np.asarray(table['observation.state'].to_pylist())[:, 0]
        np.testing.assert_allclose(actual, [0., .1, .3, .4, .5])
        human = np.asarray(table['observation.human'].to_pylist())
        self.assertEqual(human.dtype, np.dtype('float64'))
        self.assertEqual(human[0, 0], 0.123456789012345)
        self.assertEqual(self.validate()['frames'], 20)
        if self.reference_python:
            subprocess.run([self.reference_python, '-c', REFERENCE_READER,
                str(self.output), json.dumps([5]*4)], check=True,
                env={**os.environ, 'HF_HUB_OFFLINE': '1'})

    def test_planner_export_without_human_reference(self):
        raw = self.directory/'planner_raw'
        fixture(raw, human=False, reference_hands=False)
        output = self.directory/'planner_20261026'
        report = convert(raw, output, self.config, 'sim', 'local/planner_20261026',
            instruction='向前移动', workers=2)
        self.assertEqual([episode['frames'] for episode in report['episodes']], [5]*4)
        self.assertTrue(report['validation']['selection_verified'])
        table = pq.read_table(output/data_path(0))
        self.assertTrue(np.all(np.asarray(table['observation.human'].to_pylist()) == 0))
        self.assertTrue(np.all(np.asarray(table['recording.paused'].to_pylist()) == 0))
        self.assertEqual(table['action'].to_pylist()[0][0], .25)
        self.assertTrue(np.all(np.asarray(table['action'].to_pylist())[:, -12:] == 0))
        import gzip
        archive = output.with_name(output.name+'.archive')
        with gzip.open(archive/'frames/episode_000000.jsonl.gz', 'rt') as stream:
            audit = [json.loads(line) for line in stream]
        self.assertTrue(all(frame['sources']['human_aligned'][0] == 0 for frame in audit))

    def test_reject_corrupt_table_indices(self):
        path = self.output/data_path(1)
        original = path.read_bytes()
        try:
            table = pq.read_table(path)
            index = table.column_names.index('index')
            table = table.set_column(index, table.schema.field(index), pa.array([999]*5))
            pq.write_table(table, path)
            with self.assertRaisesRegex(ValueError, 'frame index mismatch'):
                self.validate()
        finally:
            path.write_bytes(original)

    def test_required_input_gaps_filter_whole_frames_and_split_episodes(self):
        raw = self.directory/'faults_raw'
        fixture(raw, faults=True)
        config = deepcopy(self.config)
        config['sources']['body_state']['max_age_s'] = .05
        config['sources']['head_rgb']['max_age_s'] = .05
        output = self.directory/'filtered_20261025'
        report = convert(raw, output, config, 'sim', 'local/filtered_20261025',
            instruction='拿起杯子', workers=2)
        self.assertEqual([e['frames'] for e in report['episodes']], [1, 2, 2]*2)
        self.assertTrue(report['validation']['required_sources_verified'])
        for plan in report['selection_audit']:
            self.assertEqual(plan['excluded_frame_ranges']['required_missing:reference'], [[0, 1]])
            self.assertEqual(plan['excluded_frame_ranges']['required_invalid:reference'], [[3, 4]])
            self.assertEqual(plan['excluded_frame_ranges']['required_stale:body_state'], [[4, 5]])
            self.assertEqual(plan['excluded_frame_ranges']['required_stale:head_rgb'], [[5, 6], [9, 10]])
        reader = DatasetReader(output)
        try:
            for episode, original_indices in enumerate(([1], [7, 8], [10, 11])*2):
                reader.load_episode(episode)
                capture = episode//3
                expected = np.asarray(original_indices)/10+capture
                np.testing.assert_allclose(reader.arrays['observation.state'][:, 0], expected)
                np.testing.assert_allclose(reader.arrays['action'][:, 0], expected+.25)
                np.testing.assert_allclose(reader.arrays['observation.human'][:, 0],
                    np.asarray(original_indices)/10+.123456789012345)
                for frame, original in enumerate(original_indices):
                    np.testing.assert_allclose(reader.image(frame).mean(), original*15+capture, atol=3)
        finally:
            reader.close()

    def test_reject_required_source_failure_in_audit(self):
        import gzip
        path = self.archive/'frames/episode_000000.jsonl.gz'
        original = path.read_bytes()
        try:
            with gzip.open(path, 'rt') as stream:
                rows = [json.loads(line) for line in stream]
            rows[0]['sources']['reference'][1] = 0
            with gzip.open(path, 'wt') as stream:
                for row in rows:
                    stream.write(json.dumps(row)+'\n')
            with self.assertRaisesRegex(ValueError, 'required source missing/invalid/stale'):
                self.validate()
        finally:
            path.write_bytes(original)

    def test_local_state_layout_and_viewer(self):
        state = self.features['observation.state']
        self.assertEqual(state['shape'], (88,))
        self.assertEqual(state['dtype'], 'float32')
        self.assertFalse(any(name.startswith('root.q') for name in state['names']))
        table = pq.read_table(self.output/data_path(0))
        actual = np.asarray(table['observation.state'].to_pylist())
        expected = np.concatenate((np.zeros(58), [1., 2., 3., 0., 0., -1.],
            np.arange(10, 16), -np.arange(10, 16), np.arange(20, 26), -np.arange(20, 26)))
        self.assertEqual(actual.shape, (5, 88))
        np.testing.assert_allclose(actual[0], expected)

        reader = DatasetReader(self.output)
        try:
            np.testing.assert_allclose(reader.state_quaternion(0)[0], [1., 0., 0., 0.])
            self.assertTrue(reader.state_quaternion(0)[1])
            indices = [reader.names['observation.state']['gravity.'+a] for a in 'xyz']
            for gravity in ([0., 0., -1.], [.3, -.4, -.5], [0., 0., 1.]):
                reader.arrays['observation.state'][0, indices] = gravity
                quaternion, valid = reader.state_quaternion(0)
                self.assertTrue(valid)
                np.testing.assert_allclose(quat_rotate(quaternion,
                    np.array(gravity)/np.linalg.norm(gravity)), [0., 0., -1.], atol=1e-7)
            reader.arrays['observation.state'][0, indices] = 0.
            self.assertFalse(reader.state_quaternion(0)[1])
        finally:
            reader.close()

    def test_viewer_rejects_old_state_shape(self):
        path = self.output/'meta/info.json'
        original = path.read_bytes()
        try:
            info = json.loads(original)
            info['features']['observation.state']['shape'] = [92]
            path.write_text(json.dumps(info))
            with self.assertRaisesRegex(ValueError, r"match feature dimensions"):
                DatasetReader(self.output)
        finally:
            path.write_bytes(original)

    def test_reject_corrupt_statistics_and_metadata(self):
        for relative, change, message in (
            ('meta/info.json', lambda rows: rows[0].update(total_frames=99), 'metadata mismatch'),
            ('meta/episodes_stats.jsonl', lambda rows:
                rows[0]['stats']['action'].update(mean=[99.]*48), 'statistics mismatch'),
        ):
            path = self.output/relative
            original = path.read_bytes()
            try:
                rows = [json.loads(line) for line in original.splitlines()]
                change(rows)
                path.write_text(''.join(json.dumps(row)+'\n' for row in rows))
                with self.assertRaisesRegex(ValueError, message):
                    self.validate()
            finally:
                path.write_bytes(original)

    def test_reject_truncated_video(self):
        path = self.output/video_path(0, 'observation.images.head_rgb')
        original = path.read_bytes()
        try:
            path.write_bytes(original[:32])
            with self.assertRaises(Exception):
                self.validate()
        finally:
            path.write_bytes(original)

    def test_single_frame_and_no_video(self):
        from robot_dataset_tools.lerobot_format import DatasetWriter
        from robot_dataset_tools.lerobot_convert import DirectEpisode
        features = {'value': dict(dtype='float64', shape=(1,), names=['value'])}
        writer = DatasetWriter(self.directory/'scalar', features, 10, 'test', robot_type='lab')
        with DirectEpisode(features, 10, 1, self.directory/'scratch') as episode:
            episode.add_frame({'value': np.array([1.23456789012345])}, task='test')
            episode.save_episode()
        episode.publish(writer)
        table = pq.read_table(writer.root/data_path(0))
        self.assertEqual(table['value'].to_pylist(), [1.23456789012345])
        self.assertEqual(sample_indices(1), [0])

    def test_chunk_boundary(self):
        from robot_dataset_tools.lerobot_format import DatasetWriter
        features = {'value': dict(dtype='float32', shape=(1,), names=['value'])}
        writer = DatasetWriter(self.directory/'chunks', features, 10, 'test', robot_type='lab')
        for i in range(1001):
            writer.save_episode(dict(value=np.array([i], dtype=np.float32),
                timestamp=np.array([0.]), frame_index=np.array([0])), {}, {})
        info = json.loads((writer.root/'meta/info.json').read_text())
        self.assertEqual(info['total_chunks'], 2)
        self.assertEqual(info['total_episodes'], 1001)
        first = pq.read_table(writer.root/'data/chunk-000/episode_000999.parquet')
        second = pq.read_table(writer.root/'data/chunk-001/episode_001000.parquet')
        self.assertEqual(first['index'].to_pylist(), [999])
        self.assertEqual(second['index'].to_pylist(), [1000])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--reference-python')
    args, remaining = parser.parse_known_args()
    ExportTest.reference_python = args.reference_python
    unittest.main(argv=[sys.argv[0], *remaining])
