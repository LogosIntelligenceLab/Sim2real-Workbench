"""Exercise episode gating and optional feedback with the demo_bot overlay."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
from mcap.reader import make_reader
import yaml


def main():
    root = Path(__file__).resolve().parents[4]
    assert os.environ['ROS_LOCALHOST_ONLY'] == '1'
    assert os.environ['SIM2REAL_ROBOT'] == 'demo_bot'
    assert 'CYCLONEDDS_URI' not in os.environ
    overlay = root / 'out/demo_bot/install'
    for pkg in ('two_axis_hand', 'demo_bot'):
        assert Path(get_package_prefix(pkg)) == overlay / pkg
    binary = root / 'install/robot_recorder/lib/robot_recorder/episode_recorder'
    node = root / 'install/robot_hand/lib/robot_hand/hand_node'
    with tempfile.TemporaryDirectory() as tmp:
        output = Path(tmp) / 'recording'
        config = Path(tmp) / 'platform.yaml'
        profile = yaml.safe_load((root / 'src/hardware/examples/demo_bot/configs/recorder.yaml').read_text())
        profile['ros_domain_id'] = int(os.environ['ROS_DOMAIN_ID'])
        config.write_text(yaml.safe_dump(profile))
        recorder = subprocess.Popen([binary, '--target', 'robot', '--config', config, '--output', output, '--num-episodes', '1',
                                     '--robot', 'demo_bot', '--hand', 'two_axis'],
                                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        hand = None
        try:
            def reply(command=None):
                if command:
                    print(command, file=recorder.stdin, flush=True)
                return json.loads(recorder.stdout.readline())

            assert reply()['state'] == 'idle'
            blocked = reply('start')
            assert blocked['state'] == 'idle' and 'Hand binding failed' in blocked['error']
            hand = subprocess.Popen([node, '--config', overlay.parent / 'hand.yaml'],
                                    env=dict(os.environ, XDG_RUNTIME_DIR=tmp))
            for _ in range(30):
                time.sleep(.2)
                if reply('start')['state'] == 'record':
                    break
            else:
                raise AssertionError('The registered hand did not become ready')
            time.sleep(.5)
            assert reply('save')['saved_count'] == 1
            assert recorder.wait(timeout=8) == 0
            saved = json.loads((output / 'collection.json').read_text())['profile']
            assert saved['hand_joints'] == {'left': ['bend', 'spread']}
            assert saved['hand_driver'] == 'two_axis'
            assert not any('/hand/right/' in t for t in saved['topics'])
            with next(output.rglob('*.mcap')).open('rb') as stream:
                topics = {c.topic for _, c, _ in make_reader(stream).iter_messages()}
            for channel in ('state', 'status', 'capabilities', 'telemetry', 'tactile'):
                assert '/hand/left/' + channel in topics, topics
            print('Hand binding, retry, single-side recording and extended feedback passed')
        finally:
            for child in (hand, recorder):
                if child and child.poll() is None:
                    child.terminate()
                    child.wait(timeout=5)


if __name__ == '__main__':
    main()
