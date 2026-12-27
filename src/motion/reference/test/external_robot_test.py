"""Drive the installed demo_bot through Reference using synthetic PicoBody input."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid
import yaml

os.environ.update(ROS_DOMAIN_ID='169', ROS_LOCALHOST_ONLY='1', SIM2REAL_ROBOT_INTERFACE='lo')
os.environ.pop('CYCLONEDDS_URI', None)
sys.dont_write_bytecode = True

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from robot_interfaces.msg import PicoBody, RobotReference, VrInput
from std_msgs.msg import String
from sensor_msgs.msg import Image

from pico_fixture import to_pico_poses

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT/'src/motion/retarget/test'))
from human_fixture import body

# PicoBody's human joint order is independent of any robot joint order.
NAMES = ('Pelvis Left_Hip Right_Hip Spine1 Left_Knee Right_Knee Spine2 Left_Ankle '
         'Right_Ankle Spine3 Left_Foot Right_Foot Neck Left_Collar Right_Collar Head '
         'Left_Shoulder Right_Shoulder Left_Elbow Right_Elbow Left_Wrist Right_Wrist '
         'Left_Hand Right_Hand').split()


def poses(hip, knee):
    aligned = np.asarray(body(0))
    # Demo Bot has two pitch hinges. PICO reports absolute segment rotations.
    for segment, angle in [('Left_Hip', hip), ('Left_Knee', hip + knee)]:
        aligned[NAMES.index(segment), 3:] = [0., math.sin(angle/2), 0., math.cos(angle/2)]
    return to_pico_poses(aligned).flatten().tolist()


def matches_hand(message, expected):
    if len(message.hands) != 1 or message.asset != 'demo_bot_two_axis':
        return False
    hand = message.hands[0]
    return (hand.name == 'left_hand' and hand.valid and hand.sample_timestamp_ns > 0
            and hand.joint_names == ['bend', 'spread'] and np.allclose(hand.joint_pos, expected, atol=.001))


def check_retarget(solver, with_hand=False):
    package = Path(get_package_share_directory('demo_bot'))
    binary = Path(get_package_prefix('robot_reference'))/'lib/robot_reference/reference_node'
    layout = json.loads((package/'robot.json').read_text())
    retarget = json.loads((package/layout['retarget_config']).read_text())
    assert layout['robot'] == retarget['robot'] == 'demo_bot'
    assert layout['joints'] == retarget['reference_joint_names'] == ['hip_joint', 'knee_joint']
    # Resolve retarget.json relative to the installed Reference config.
    command = [binary, '--robot', layout['robot'], '--config', package/layout['reference_config'],
               '--target', 'simulator', '--no-viewer', '--no-voice-prompts',
               '--actual-human-height', '1.8', '--min-link-height-align-strategy', 'none']
    command += ['--retarget-config', package/solver]
    if with_hand:
        command += ['--hand', 'two_axis']
    subprocess.run([*command, '--check'], timeout=12, check=True)
    incompatible = (['--body-only'], 'conflicting') if with_hand else (['--retarget-hands'], 'Unsupported hand')
    for args, error in [incompatible, (['--input-source', 'unknown'], 'Unknown input source')]:
        result = subprocess.run([*command, '--check', *args], capture_output=True, text=True, timeout=12)
        assert result.returncode != 0 and error in result.stderr, result.stderr

    rclpy.init()
    node = rclpy.create_node('external_robot_reference_test')
    refs, statuses = [], []
    node.create_subscription(RobotReference, '/robot/reference', refs.append, 128)
    node.create_subscription(String, '/sim/reference/status', lambda m: statuses.append(json.loads(m.data)), 32)
    publisher = node.create_publisher(PicoBody, '/pico/body_raw', 8)
    raw = PicoBody(stream_id=str(uuid.uuid4()), joint_names=NAMES)
    raw.header.frame_id = 'pico_sdk_unity'
    if with_hand:
        controls = node.create_publisher(VrInput, '/pico/controllers', 8)
        grip = VrInput(stream_id=raw.stream_id, left_valid=True)
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            for target in [(0., 0.), (.22, -.32)]:
                raw.joint_poses = poses(*target)
                closure = float(target[0] != 0.)
                expected = [closure, -.4 * closure]
                start, previous_status = len(refs), len(statuses)
                deadline = time.monotonic() + 10
                while time.monotonic() < deadline:
                    if process.poll() is not None:
                        log.seek(0)
                        raise AssertionError(log.read())
                    raw.sequence += 1
                    raw.header.stamp = node.get_clock().now().to_msg()
                    raw.sample_timestamp_ns = raw.body_timestamp_ns = time.monotonic_ns()
                    if with_hand:
                        grip.header = raw.header
                        grip.sequence = raw.sequence
                        grip.sample_timestamp_ns = grip.read_timestamp_ns = raw.sample_timestamp_ns
                        grip.left_trigger = closure
                        controls.publish(grip)
                    publisher.publish(raw)
                    rclpy.spin_once(node, timeout_sec=.01)
                    time.sleep(.003)
                    if (len(refs) >= start + 20 and len(statuses) > previous_status
                            and not statuses[-1]['holding']
                            and (not with_hand or all(matches_hand(m, expected) for m in refs[-5:]))
                            and all(np.allclose(m.joint_pos, target, atol=.025) for m in refs[-5:])):
                        break
                else:
                    raise AssertionError((target, [list(m.joint_pos) for m in refs[-3:]], statuses[-1:]))
                status = statuses[-1]
                assert status['mode'] == 'retarget' and set(status['supported_modes']) == {'retarget', 'planner', 'vla'}, status
                assert not any(status[key] for key in ('error', 'candidate_error', 'retarget_error')), status
            for m in refs:
                assert m.schema_version == 2
                if with_hand:
                    assert m.asset == 'demo_bot_two_axis' and len(m.hands) <= 1
                else:
                    assert m.asset == 'demo_bot_2dof' and not m.hands
                assert len(m.joint_pos) == 2 and np.all(np.abs(m.joint_pos) <= 1.5)
                assert np.isfinite(m.root_pos_w).all() and abs(np.linalg.norm(m.root_quat_wxyz)-1) < 1e-4
            assert all(a.stream_id == b.stream_id and a.sequence < b.sequence
                       and a.sample_timestamp_ns < b.sample_timestamp_ns for a, b in zip(refs, refs[1:]))
            print(f'demo_bot two-joint PicoBody -> {solver} -> RobotReference passed ({len(refs)} frames)')
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            node.destroy_node()
            rclpy.shutdown()


def check_python(package, binary, standalone):
    import msgpack
    import zmq
    from robot_reference.worker import contract, handle

    class Worker:
        def contract(self):
            return dict(robot='demo_bot', asset='demo_bot_2dof', history_frames=1, fps=50.,
                        joint_names=['hip_joint', 'knee_joint'], representation='xyz_wxyz_q2')

        def infer(self, request, observations):
            assert request['history'].shape == (1, 9)
            return [[0., 0., .81, 1., 0., 0., 0., .125, -.125]] * 10

    backend = Worker()
    metadata = contract(backend)
    mismatches = [dict(robot='other'), dict(asset='other_revision'),
                  dict(joint_names=list(reversed(metadata['joint_names'])))]
    with zmq.Context() as context, context.socket(zmq.ROUTER) as socket:
        socket.linger = 0
        port = socket.bind_to_random_port('tcp://127.0.0.1')
        profile = yaml.safe_load(standalone.read_text())
        profile['python'] = dict(endpoint=f'tcp://127.0.0.1:{port}', timeout_s=1.)
        standalone.write_text(yaml.safe_dump(profile))

        def respond(refs):
            if not socket.poll(0):
                return
            identity, payload = socket.recv_multipart()
            request = msgpack.unpackb(payload, raw=False)
            if request['type'] == 'metadata':
                assert not refs, 'Published before accepting the correct worker contract'
                override = mismatches.pop(0) if mismatches else {}
            else:
                assert not mismatches and request['type'] == 'infer'
                override = {}
            reply = handle(backend, request, {**metadata, **override})
            assert reply['ok'], reply
            socket.send_multipart([identity, msgpack.packb(reply, use_bin_type=True)])

        check_standalone('python', package, binary, standalone, respond)
        assert not mismatches


def check_standalone(mode, package, binary, standalone, respond=None, with_hand=False):
    command = [binary, '--robot', 'demo_bot', '--config', standalone,
               '--initial-mode', mode, '--no-viewer', '--no-voice-prompts']
    if with_hand:
        command += ['--hand', 'two_axis']
    subprocess.run([*command, '--check'], check=True, timeout=15)
    if mode != 'python':
        forbidden = subprocess.run([*command, '--check', '--target', 'robot'], capture_output=True, timeout=15)
        assert forbidden.returncode and b'target' in forbidden.stderr
    if mode == 'vla':
        config = yaml.safe_load((package/('vla_two_axis.yaml' if with_hand else 'vla.yaml')).read_text())
        if with_hand:
            result = subprocess.run([*command, '--check', '--vla-config', package/'vla.yaml'],
                                    capture_output=True, timeout=15)
            assert result.returncode and b'assembly' in result.stderr
        for change in (dict(joint_names=['knee_joint', 'hip_joint']), dict(robot='g1'),
                       dict(asset='wrong_revision'), dict(protocol='sim2real_g1_vla_v1'), dict(hand_id='revo2'), dict(protocol='missing_vla')):
            invalid = standalone.parent/'bad.yaml'
            invalid.write_text(yaml.safe_dump({**config, **change}))
            result = subprocess.run([*command, '--check', '--vla-config', invalid], capture_output=True, timeout=15)
            assert result.returncode and result.stderr, change

    rclpy.init()
    node = rclpy.create_node('external_motion_test')
    refs, states = [], []
    node.create_subscription(RobotReference, '/robot/reference', refs.append, 128)
    node.create_subscription(String, '/sim/reference/status', lambda m: states.append(json.loads(m.data)), 32)
    camera = node.create_publisher(Image, '/sim/camera/tracking/image_raw', 2)
    control = node.create_publisher(String, '/sim/reference/command', 4)
    image = Image(width=2, height=1, encoding='rgb8', step=6, data=[0, 0, 0, 255, 255, 255])
    child = subprocess.Popen(command)

    def wait_for(bend, hand=None):
        begin = len(refs)
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            assert child.poll() is None, mode
            if mode == 'vla':
                camera.publish(image)
            if respond:
                respond(refs)
            rclpy.spin_once(node, timeout_sec=.02)
            if (len(refs) >= begin + 10 and states and states[-1]['supported_modes'] == [mode]
                    and (not with_hand or all(matches_hand(m, hand or [.5 + bend, -bend]) for m in refs[-5:]))
                    and all(np.allclose(m.joint_pos, [bend, -bend]) for m in refs[-5:])):
                return
        raise AssertionError((mode, [list(m.joint_pos) for m in refs[-4:]], states[-1:]))

    try:
        if mode == 'planner':
            wait_for(.15)
        elif mode == 'python':
            wait_for(.125)
        else:
            wait_for(.2)
            control.publish(String(data=json.dumps(dict(instruction='mirror'))))
            wait_for(-.2)
            image.data = [255, 255, 255, 0, 0, 0]
            wait_for(.2)
        if with_hand:
            initial = [.25, -.125]
            assert matches_hand(refs[0], initial)
            control.publish(String(data=json.dumps(dict(reset_vla=True, request_id=str(uuid.uuid4()),
                                                        stream_id=states[-1]['stream_id'],
                                                        expires_ns=time.time_ns()+1_500_000_000))))
            wait_for(0., initial)
            assert all(len(m.hands) == 1 and m.hands[0].valid and m.asset == 'demo_bot_two_axis' for m in refs)
            assert any(.3 < m.hands[0].joint_pos[0] < .6 and 0. < m.joint_pos[0] < .2 for m in refs)
        else:
            assert all(m.asset == 'demo_bot_2dof' and not m.hands for m in refs)
        assert node.count_publishers('/robot/body') == 0
        print(f'Independent demo {mode} produced {len(refs)} references without Retarget')
    finally:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=10)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
            raise
        finally:
            node.destroy_node()
            rclpy.shutdown()
    assert child.returncode == 0


if __name__ == '__main__':
    package = Path(get_package_share_directory('demo_bot'))
    binary = Path(get_package_prefix('robot_reference'))/'lib/robot_reference/reference_node'
    manifest = json.loads(subprocess.check_output([binary, '--describe']))
    for family, name in [('retarget', 'demo_pitch'), ('planner', 'demo_planner'), ('vla_backends', 'demo_vision')]:
        assert name in manifest[family], manifest
    # The CLI must select the installed profile without an explicit --config.
    subprocess.run([binary, '--robot', 'demo_bot', '--check'], check=True, timeout=15)
    assert 'trigger' in manifest['hand_mappers']
    for hand in ('none', 'two_axis'):
        subprocess.run([binary, '--robot', 'demo_bot', '--hand', hand, '--check'], check=True, timeout=15)
    invalid = subprocess.run([binary, '--robot', 'demo_bot', '--hand', 'revo2', '--check'],
                             capture_output=True, timeout=15)
    assert invalid.returncode and invalid.stderr
    for solver in ('retarget.json', 'pitch.json'):
        check_retarget(solver)
    check_retarget('pitch.json', with_hand=True)
    with tempfile.TemporaryDirectory() as directory:
        standalone = Path(directory)/'reference.yaml'
        profile = yaml.safe_load((package/'reference.yaml').read_text())
        del profile['retarget_config']
        standalone.write_text(yaml.safe_dump(profile))
        for mode in ('planner', 'vla'):
            check_standalone(mode, package, binary, standalone)
        check_standalone('vla', package, binary, standalone, with_hand=True)
        if manifest['python']:
            check_python(package, binary, standalone)
