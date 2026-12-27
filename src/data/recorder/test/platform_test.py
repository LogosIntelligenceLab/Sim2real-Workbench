"""Test one independently registered robot, its TTS helper and raw ROS state."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import uuid

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "scripts/test"))
from voice_fixture import voice_fixture

os.environ.update(ROS_DOMAIN_ID='205', ROS_LOCALHOST_ONLY='1')
os.environ.pop('CYCLONEDDS_URI', None)
os.environ.pop('SIM2REAL_ROBOT', None)
import rclpy
from rclpy.serialization import deserialize_message
import rosbag2_py
from robot_interfaces.msg import RobotState


def main(recorder, template, root, env, spoken):
    # Deliberately exercise distinct robot ID, package and provider names.
    robot = 'fixture_bot'
    pkg = 'recorder_fixture'
    resource = root/'share/ament_index/resource_index'
    for kind, key, value in [('robot_bodies', robot, pkg), ('packages', pkg, '')]:
        (resource/kind).mkdir(parents=True)
        (resource/kind/key).write_text(value)
    (root/'share'/pkg).mkdir()
    layout = dict(schema_version=1, robot=robot, vendor='test', root_body='base',
                  asset='fixture_2dof', joints=['hip', 'knee'], voice_provider=pkg+'/tts')
    (root/'share'/pkg/'robot.json').write_text(json.dumps(layout))
    profile = yaml.safe_load(Path(template).read_text())
    profile['robot'] = robot
    profile['ros_domain_id'] = int(env['ROS_DOMAIN_ID'])
    config = root/'profile.yaml'
    config.write_text(yaml.safe_dump(profile))
    output = root/'recording'
    args = [recorder, '--target', 'robot', '--config', config, '--output', output, '--num-episodes', '1',
            '--robot', robot, '--voice-prompts']
    rclpy.init()
    node = rclpy.create_node('platform_fixture')
    publisher = node.create_publisher(RobotState, '/robot/state', 8)
    msg = RobotState(robot=robot, joint_names=layout['joints'], source_kind='robot',
                     stream_id=str(uuid.uuid4()), joint_pos=[0., 0.25], joint_vel=[0., 0.],
                     root_quat_wxyz=[1., 0., 0., 0.], projected_gravity_b=[0., 0., -1.])
    process = subprocess.Popen(args, stdin=subprocess.PIPE, env=env, text=True)
    try:
        process.stdin.write('start\n')
        process.stdin.flush()
        deadline = time.monotonic()+12
        while not publisher.get_subscription_count():
            assert process.poll() is None and time.monotonic() < deadline, 'no state subscription'
            rclpy.spin_once(node, timeout_sec=.05)
        for i in range(25):
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.source_monotonic_ns = time.monotonic_ns()
            msg.source_tick = msg.sequence = i
            publisher.publish(msg)
            time.sleep(.02)
        process.communicate('save\n', timeout=12)
        assert process.returncode == 0
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
        node.destroy_node()
        rclpy.shutdown()
    summary = json.loads((output/'collection.json').read_text())
    recorded = summary['profile']
    assert recorded['robot'] == robot and recorded['asset'] == layout['asset']
    assert recorded['joint_names'] == layout['joints'] and recorded['input_source'] == 'state'
    deadline = time.monotonic() + 2
    while len(spoken.read_text().splitlines()) < 3 and time.monotonic() < deadline:
        time.sleep(.01)
    assert spoken.read_text().splitlines() == ['采集就绪。', '开始第1条。', '采集完成，共1条。']
    reader = rosbag2_py.SequentialReader()
    bag = output/summary['episodes'][0]/'rosbag'
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    topic, payload, _ = reader.read_next()
    restored = deserialize_message(payload, RobotState)
    assert topic == '/robot/state' and restored.robot == robot
    assert restored.joint_names == layout['joints'] and list(restored.joint_pos) == [0., 0.25]
    del reader

    # Resume an already saved task, then lose the command pipe or the runner.
    resume = args[:-1] + ['--resume']
    resume[resume.index('--num-episodes') + 1] = '2'
    for signal_exit in (False, True):
        with subprocess.Popen(resume, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              env=env, text=True) as child:
            assert json.loads(child.stdout.readline())['state'] == 'idle'
            if signal_exit:
                child.terminate()
            else:
                child.stdin.close()
            assert child.wait(timeout=6) == 0
        final = json.loads((output/'collection.json').read_text())
        assert final['phase'] == 'finished' and final['episodes'] == summary['episodes']

    # A generated profile binds not just the joint count, but their order.
    profile.update(robot=robot, joint_names=list(reversed(layout['joints'])))
    config.write_text(yaml.safe_dump(profile))
    result = subprocess.run(args, env=env, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=5)
    assert result.returncode != 0 and 'layout disagree' in result.stderr, result.stderr


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='recorder-platform-') as directory:
        with voice_fixture(directory, 'fixture_bot', 'recorder_fixture/tts') as (env, spoken):
            main(*sys.argv[1:], Path(directory), env, spoken)
