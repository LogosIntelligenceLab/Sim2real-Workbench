"""Read real split MCAPs without requiring a live ROS graph."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from mcap.writer import Writer
from robot_recorder.verify_episode import verify_episode, check_interrupted


class EpisodeVerification(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.episode = self.root/'episodes/episode_000000'
        self.bag = self.episode/'rosbag'
        self.bag.mkdir(parents=True)
        self.stamp = '1797499781262255940'
        (self.episode/'session.json').write_text(json.dumps(dict(
            start_unix_ns=int(self.stamp), episode_index=0, bag_closed=True)))
        self.topics = {'/state': dict(type='pkg/msg/A', required=True),
                       '/wrist': dict(type='pkg/msg/B', required=False)}
        paths = ['first.mcap', 'second.mcap']
        for name in paths:
            with (self.bag/name).open('wb') as stream:
                writer = Writer(stream, enable_data_crcs=True)
                writer.start(profile='ros2')
                schema = writer.register_schema('pkg/msg/A', 'ros2msg', b'uint8 data')
                channel = writer.register_channel('/state', 'cdr', schema)
                writer.add_message(channel, 1, b'\x00\x01\x00\x00\x01', 1)
                writer.finish()
        metadata = dict(relative_file_paths=paths, message_count=2,
                        topics_with_message_count=[dict(topic_metadata=dict(name='/state'), message_count=2)])
        (self.bag/'metadata.yaml').write_text(json.dumps(dict(rosbag2_bagfile_information=metadata)))

    def check_episode(self):
        (self.root/'collection.json').write_text(json.dumps(dict(
            format='raw_ros_episodes_v2', episodes=['episodes/episode_000000'],
            profile=dict(topics=self.topics))))
        return verify_episode(self.root, self.episode.name, self.stamp)

    def test_coverage(self):
        result = self.check_episode()
        self.assertEqual(result['counts'], {'/state': 2})
        self.assertEqual(result['missing_optional'], ['/wrist'])
        self.assertTrue(result['passed'])
        self.topics['/reference'] = dict(type='pkg/msg/C', required=True)
        result = self.check_episode()
        self.assertFalse(result['passed'])
        self.assertEqual(result['missing_required'], ['/reference'])

    def test_mismatched_schema(self):
        self.topics['/state']['type'] = 'pkg/msg/B'
        result = self.check_episode()
        self.assertFalse(result['passed'])
        self.assertEqual(result['mismatched'], ['/state'])

    def test_missing_part_and_link(self):
        path = self.bag/'first.mcap'
        path.unlink()
        with self.assertRaisesRegex(ValueError, 'MCAP'):
            self.check_episode()
        path.symlink_to('second.mcap')
        with self.assertRaisesRegex(ValueError, '符号链接'):
            self.check_episode()

    def test_empty_bag_identifies_missing_signals(self):
        for path in self.bag.glob('*.mcap'):
            with path.open('wb') as stream:
                writer = Writer(stream)
                writer.start(profile='ros2')
                writer.finish()
        path = self.bag/'metadata.yaml'
        path.write_text(path.read_text().replace('"message_count": 2', '"message_count": 0'))
        result = self.check_episode()
        self.assertFalse(result['passed'])
        self.assertEqual(result['missing_required'], ['/state'])

    def test_wrong_count(self):
        path = self.bag/'metadata.yaml'
        path.write_text(path.read_text().replace('"message_count": 2', '"message_count": 3'))
        with self.assertRaisesRegex(ValueError, '消息计数'):
            self.check_episode()

    def test_replaced_episode(self):
        self.stamp = str(int(self.stamp)+1)
        with self.assertRaisesRegex(ValueError, '已变更'):
            self.check_episode()

    def test_interrupted_collection_must_match_disk_and_pass_readback(self):
        self.check_episode()
        manifest = self.root/'collection.json'
        session = self.episode/'session.json'
        collection = dict(json.loads(manifest.read_text()), phase='collecting', saved_count=1)
        manifest.write_text(json.dumps(collection))
        session.write_text(json.dumps(dict(json.loads(session.read_text()), phase='saved')))
        check_interrupted(self.root, collection, verify_bags=True)
        for name in ['.episode_000001.aBc123', 'episode_000001']:
            unexpected = self.episode.parent/name
            unexpected.mkdir()
            with self.assertRaises(ValueError):
                check_interrupted(self.root, collection, verify_bags=False)
            unexpected.rmdir()
        (self.bag/'second.mcap').unlink()
        with self.assertRaisesRegex(ValueError, 'MCAP'):
            check_interrupted(self.root, collection, verify_bags=True)


if __name__ == '__main__':
    unittest.main()
