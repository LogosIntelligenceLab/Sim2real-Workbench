"""Check the rendered SMPL bones after PICO translation, without RobotIO."""
import json
from importlib.metadata import version
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import uuid

os.environ.update(
    ROS_DOMAIN_ID='232', ROS_LOCALHOST_ONLY='0',
    CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')

import msgpack
import numpy as np
import rclpy
from robot_interfaces.msg import PicoBody
from websockets.sync.client import connect
import zstandard


def main(binary, root):
    root = Path(root).resolve()
    assets = root / 'checkpoints/smplh-viewer/manifest.json'
    if not assets.is_file():
        print('Prepared SMPL preview assets unavailable')
        return 77
    manifest = json.loads(assets.read_text())
    names = json.loads((root / 'src/motion/human_input/test/pico_standing.json').read_text())['joint_names']
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    rclpy.init()
    node = rclpy.create_node('smpl_translation_test')
    publisher = node.create_publisher(PicoBody, '/pico/body_raw', 8)
    stream, sequence = str(uuid.uuid4()), 0
    positions = np.asarray(manifest['joints'][:22], dtype=float)
    rotations = np.tile([1., 0., 0., 0.], (22, 1))
    received_bones = set()
    with tempfile.TemporaryDirectory(prefix='smpl-translation-') as directory:
        log_path = Path(directory) / 'viewer.log'
        with log_path.open('w') as log:
            child = subprocess.Popen([
                binary, '--port', str(port),
                '--mesh-assets', str(assets)], stdout=log, stderr=subprocess.STDOUT)
            ws = None
            try:
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    assert child.poll() is None, log_path.read_text()
                    try:
                        ws = connect(f'ws://127.0.0.1:{port}', open_timeout=1,
                                     max_size=50 * 1024 * 1024, compression=None,
                                     subprotocols=['viser-v' + version('viser')])
                        break
                    except OSError:
                        time.sleep(.05)
                assert ws is not None, log_path.read_text()

                def pump(seconds, root_position=None):
                    nonlocal sequence
                    deadline = time.monotonic() + seconds
                    while time.monotonic() < deadline:
                        if root_position is not None:
                            sequence += 1
                            raw = PicoBody()
                            raw.header.frame_id = 'pico_sdk_unity'
                            raw.header.stamp = node.get_clock().now().to_msg()
                            raw.stream_id, raw.sequence = stream, sequence
                            raw.sample_timestamp_ns = raw.body_timestamp_ns = time.monotonic_ns()
                            raw.joint_names = names
                            poses = np.zeros((24, 7))
                            poses[:, :3] = root_position
                            poses[:, 6] = 1.
                            raw.joint_poses = poses.ravel().tolist()
                            publisher.publish(raw)
                        rclpy.spin_once(node, timeout_sec=.005)
                        try:
                            frame = ws.recv(timeout=.015)
                        except TimeoutError:
                            continue
                        # Decode Viser's compressed metadata; bone transforms are
                        # scalar tuples and need none of the appended mesh buffers.
                        size = int.from_bytes(frame[8:16], 'little')
                        payload = msgpack.unpackb(zstandard.ZstdDecompressor().decompress(
                            frame[16:16 + size]), raw=False)
                        for message in payload['messages']:
                            if message.get('name') != '/smpl/mesh':
                                continue
                            if message['type'] == 'SetBonePositionMessage':
                                positions[message['bone_index']] = message['position']
                                received_bones.add(message['bone_index'])
                            elif message['type'] == 'SetBoneOrientationMessage':
                                rotations[message['bone_index']] = message['wxyz']
                        assert child.poll() is None, log_path.read_text()

                # A malformed first frame must not poison the translation origin.
                pump(.5, [float('nan'), 3., 4.])
                initial_root = np.array([2., 3., 4.])
                pump(1., initial_root)
                initial_positions, initial_rotations = positions.copy(), rotations.copy()
                np.testing.assert_allclose(initial_positions[0], manifest['joints'][0], atol=1e-6)
                received_bones.clear()
                displacement = np.array([.4, .25, -.3])
                pump(1.6, initial_root + displacement)
                assert received_bones == set(range(22)), received_bones
                np.testing.assert_allclose(positions, initial_positions + displacement, atol=1e-6)
                np.testing.assert_allclose(rotations, initial_rotations, atol=1e-6)
                # The mesh's fixed +90-degree X rotation maps Unity Y to world Z.
                world_delta = (positions[0] - initial_positions[0])[[0, 2, 1]] * [1, -1, 1]
                np.testing.assert_allclose(world_delta, [.4, .3, .25], atol=1e-6)
                pump(.6)  # A gap in the same stream must keep the first origin.
                pump(.5, initial_root + displacement * 2)
                np.testing.assert_allclose(positions, initial_positions + displacement * 2, atol=1e-6)
                stream = str(uuid.uuid4())
                pump(.3, [10., float('inf'), -20.])
                pump(.7, [10., 6., -20.])
                np.testing.assert_allclose(positions, initial_positions, atol=1e-6)
                pump(.5, [10., 6.2, -20.])
                np.testing.assert_allclose(positions, initial_positions + [0., .2, 0.], atol=1e-6)
                print('Rendered SMPL translation preserves XYZ metres, stair height, rotations, '
                      'same-stream recovery and valid-frame stream origins')
            except Exception:
                print(log_path.read_text(), file=sys.stderr)
                raise
            finally:
                if ws is not None:
                    ws.close()
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
                node.destroy_node()
                rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:]))
