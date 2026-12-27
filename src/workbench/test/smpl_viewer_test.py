"""Real read-only SMPL preview, ROS input and proxied WebSocket on isolated ports/domain."""
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time
from urllib.request import Request, urlopen

import msgpack
import numpy as np
import rclpy
from robot_interfaces.msg import PicoBody
import viser
from websockets.sync.client import connect
import zstandard


def messages(wire):
    size = int.from_bytes(wire[8:16], "little")
    batch = msgpack.unpackb(zstandard.ZstdDecompressor().decompress(wire[16:16+size]), raw=False)
    offset = 16 + size
    buffers = []
    for length in batch['binaryBufferLengths']:
        offset = (offset + 7) // 8 * 8
        buffers.append(wire[offset:offset+length])
        offset += length
    return batch['messages'], buffers


def main(binary, root):
    data = Path(root) / 'install' / 'robot_human_input/share/robot_human_input/data'
    if not (data / 'smplh_viewer/manifest.json').is_file():
        print('SMPL viewer test needs the installed SMPL-H viewer mesh')
        raise SystemExit(77)
    os.environ.update(ROS_DOMAIN_ID='218', SIM2REAL_ROBOT_INTERFACE='lo', ROS_LOCALHOST_ONLY='0',
        CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
    rclpy.init()
    node = rclpy.create_node('smpl_viewer_test')
    publisher = node.create_publisher(PicoBody, '/pico/body_raw', 1)
    ports = []
    for _ in range(2):
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            ports.append(sock.getsockname()[1])
    port, viewer_port = ports
    with tempfile.TemporaryDirectory(prefix='smpl-viewer-') as directory:
        base = Path(directory)
        server = subprocess.Popen([binary, '--host', '127.0.0.1', '--port', str(port),
            '--smpl-viewer-port', str(viewer_port), '--state-dir', str(base/'state'),
            '--collections-dir', str(base/'collections')], cwd=root)

        def request(path='/api/status', body=None):
            with urlopen(Request(f'http://127.0.0.1:{port}{path}',
                data=None if body is None else json.dumps(body).encode(),
                headers={'Content-Type': 'application/json'}), timeout=10) as response:
                return json.load(response)

        instance = None
        try:
            deadline = time.monotonic() + 10
            while True:
                try:
                    state = request()
                    break
                except OSError:
                    assert time.monotonic() < deadline, 'Workbench startup timed out'
                    time.sleep(.1)
            for assembly in ('g1', 'g1_revo2'):
                request('/api/target', {'target': 'robot', 'assembly': assembly})
                state = request()
                assert state['assembly'] == assembly and state['capabilities']['smpl']
            assert not state['modules']['smpl']['active']
            assert str(viewer_port) in state['modules']['smpl']['command']
            instance = request('/api/tasks/smpl/start', {'request_id': 'preview'})['instance_id']
            deadline = time.monotonic() + 30
            while True:
                state = request()
                if state['modules']['smpl'].get('viewer_proxy_url'):
                    break
                assert time.monotonic() < deadline, request('/api/logs/smpl')
                time.sleep(.1)
            assert state['modules']['smpl']['viewer_proxy_url'] == '/viewers/smpl/'
            assert not any(state['modules'][task]['active'] for task in ('retarget', 'wbc', 'collection'))
            with urlopen(f'http://127.0.0.1:{port}/viewers/smpl/', timeout=5) as response:
                assert b'<html' in response.read().lower()
            with connect(f'ws://127.0.0.1:{port}/viewers/smpl/',
                         subprotocols=[f'viser-v{viser.__version__}'], max_size=8*1024*1024) as ws:
                msg = PicoBody()
                msg.header.frame_id = 'pico_sdk_unity'
                msg.stream_id = '11111111-1111-4111-8111-111111111111'
                msg.joint_names = json.loads((Path(root)/'src/motion/human_input/test/pico_standing.json').read_text())['joint_names']
                raw = np.zeros((24, 7))
                raw[:, 6] = 1
                seen_mesh = False
                seen_timing = False
                positions = np.zeros((22, 3))
                rotations = np.zeros((22, 4))

                def array(spec, buffers):
                    return np.frombuffer(buffers[spec['__binary_index']], dtype=spec['dtype'])

                def pose():
                    nonlocal seen_mesh, seen_timing
                    deadline = time.monotonic() + 8
                    while time.monotonic() < deadline:
                        msg.sequence += 1
                        msg.sample_timestamp_ns = time.monotonic_ns()
                        msg.joint_poses = raw.ravel().tolist()
                        publisher.publish(msg)
                        try:
                            batch, buffers = messages(ws.recv(timeout=.1))
                        except TimeoutError:
                            continue
                        if 'SMPL 转换' in str(batch) and 'Viewer 取帧' in str(batch) and '近 5 秒最大' in str(batch):
                            seen_timing = True
                        moved = False
                        for entry in batch:
                            if entry.get('name') != '/smpl/mesh':
                                continue
                            if entry['type'] == 'SkinnedMeshMessage':
                                props = entry['props']
                                assert array(props['vertices'], buffers).size == 6890*3
                                assert array(props['faces'], buffers).size == 13776*3
                                assert array(props['skin_weights'], buffers).size == 6890*4
                                positions[:] = array(props['bone_positions'], buffers).reshape(22, 3)
                                seen_mesh = True
                            elif entry['type'] == 'SetBonePositionMessage':
                                positions[entry['bone_index']] = entry['position']
                                moved = True
                            elif entry['type'] == 'SetBoneOrientationMessage':
                                rotations[entry['bone_index']] = entry['wxyz']
                        if seen_mesh and moved:
                            assert np.isfinite(positions).all() and np.ptp(positions[:, 1]) > .5
                            return positions.copy(), rotations.copy()
                    raise AssertionError('No skinned SMPL mesh update over the proxied WebSocket')

                first, initial_rotations = pose()
                # With identity SDK rotations, the mesh root is Y-180, matching
                # the old SMPL-H viewer; it must not retain SONIC's base correction.
                assert abs(initial_rotations[0, 2]) > .999, initial_rotations[0]
                raw[18, 5:7] = (2**-.5, 2**-.5)
                for _ in range(8):
                    changed, changed_rotations = pose()
                    if not np.allclose(first, changed):
                        break
                assert not np.allclose(first, changed), 'SMPL pose did not move'
                expected_elbow = np.array([0, -2**-.5, 2**-.5, 0])
                assert abs(np.dot(changed_rotations[18], expected_elbow)) > .999, changed_rotations[18]
                assert seen_timing, 'Missing input/display FPS and frame-gap panel'
                # At 60 Hz input, conversion must follow the input rather than
                # silently taking the latest pose on the former 30 Hz timer.
                finished = threading.Event()

                def stream():
                    deadline = time.monotonic()
                    while not finished.is_set():
                        msg.sequence += 1
                        msg.sample_timestamp_ns = time.monotonic_ns()
                        publisher.publish(msg)
                        deadline += 1/60
                        finished.wait(max(0, deadline-time.monotonic()))

                producer = threading.Thread(target=stream)
                producer.start()
                try:
                    deadline = time.monotonic() + 5
                    while time.monotonic() < deadline:
                        batch, _ = messages(ws.recv(timeout=2))
                        match = re.search(r'SMPL 转换：([0-9.]+) FPS', str(batch))
                        if match and float(match[1]) > 45:
                            break
                    else:
                        raise AssertionError('SMPL conversion did not follow 60 Hz input')
                finally:
                    finished.set()
                    producer.join(timeout=2)
                # With no more ROS input the UI must report stale data.
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    batch, _ = messages(ws.recv(timeout=2))
                    if 'PICO 输入已中断' in str(batch):
                        break
                else:
                    raise AssertionError('Missing stale-input notice')
            request('/api/tasks/smpl/stop', {'request_id': 'stop-preview', 'instance_id': instance})
            deadline = time.monotonic() + 10
            while request()['modules']['smpl']['active']:
                assert time.monotonic() < deadline
                time.sleep(.1)
            instance = None
            with socket.socket() as sock:
                assert sock.connect_ex(('127.0.0.1', viewer_port)) != 0, 'Viewer listener leaked'
        finally:
            try:
                if instance:
                    request('/api/tasks/smpl/stop', {'request_id': 'cleanup', 'instance_id': instance})
                    time.sleep(.5)
            finally:
                server.terminate()
                server.wait(timeout=10)
                node.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    main(*sys.argv[1:])
