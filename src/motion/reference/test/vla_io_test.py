"""A different WebSocket model: no cameras, reordered fields and two virtual joints."""
import os
os.environ.update(ROS_DOMAIN_ID='206', ROS_LOCALHOST_ONLY='0',
                  CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
import json
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import RobotReference, RobotState
from std_msgs.msg import String
from vla_fixture import JOINT_NAMES, pack, unpack
from websockets.sync.server import serve
from websockets.exceptions import ConnectionClosed
import yaml


def main(binary, root):
    root = Path(root).resolve()
    out = root / 'out/inference-io/custom'
    out.mkdir(parents=True, exist_ok=True)
    base = root / 'configs/robots/g1'
    config = yaml.safe_load((base / 'inference/simulator.yaml').read_text())
    joints = list(reversed(JOINT_NAMES))
    config['io'] = dict(representation='custom_pose', data_id=3, stat_key='test',
                        body_joints=joints, hands=dict(left=['curl', 'spread']), missing_hands='zeros',
                        history=3, instruction=False, root_frame='world',
                        inputs=['left_hand.joint_pos', 'body.joint_vel', 'body.joint_pos'],
                        outputs=['root.orientation', 'left_hand.joint_pos', 'root.position', 'body.joint_pos'])
    pose = yaml.safe_load((base / 'reference.yaml').read_text())['standing_pose']
    seed = np.array([pose['joint_pos'][name] for name in joints], dtype=np.float32)
    meta = dict(protocol=config['protocol'], stat_key='test', data_id=3, action_representation='custom_pose',
                state_dim=60, action_shape=[1, 5, 38], fps=25, joint_names=joints,
                hand_joint_names=[['curl', 'spread'], []], reference_history_len=3,
                state_layout=['left_q2', 'dq29', 'q29'], action_layout=['world_wxyz4', 'left_q2', 'world_xyz3', 'q29'],
                root_z_mode='absolute', quaternion_order='wxyz', position_units='m', joint_units='rad')
    refs, states, errors, calls = [], [], [], []
    compatible = threading.Event()

    def handler(ws):
        try:
            for raw in ws:
                request = unpack(raw)
                rid = request['request_id']
                if request['type'] == 'metadata':
                    # Same dimensions, wrong order: must be rejected before the first publication.
                    m = meta if compatible.is_set() else dict(meta, state_layout=['left_q2', 'q29', 'dq29'])
                    ws.send(pack(dict(type='metadata', request_id=rid, ok=True, metadata=m)))
                    continue
                data = request['payload']
                assert compatible.is_set() and 'instructions' not in data and 'batch_images' not in data
                assert data['data_id'] == [3] and data['stat_key'] == 'test'
                np.testing.assert_allclose(data['state'][0][0], np.r_[0., 0., np.arange(29)[::-1], seed])
                history = np.asarray(data['reference_history'])
                assert history.shape == (1, 3, 38) and np.allclose(history[:, :, 4:6], 0)
                if calls:
                    np.testing.assert_allclose(history[0, -1, 9:], seed, atol=1e-6)
                a = np.zeros((1, 5, 38), dtype='<f4')
                a[:, :, 0] = 1
                a[:, :, 4:6] = .3
                a[:, :, 6:9] = [.12, .04, .8]
                a[:, :, 9:] = seed
                calls.append(rid)
                ws.send(pack(dict(type='inference_result', request_id=rid, ok=True, data=dict(actions=a))))
        except ConnectionClosed:
            pass  # The client closes after a rejected handshake or a completed request.
        except Exception as error:
            errors.append(repr(error))

    server = serve(handler, '127.0.0.1', 0, compression=None)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    config.update(enable_rtc=False, host='127.0.0.1', port=server.socket.getsockname()[1], timeout_s=1.)
    path = out / 'model.yaml'
    path.write_text(yaml.safe_dump(config))
    rclpy.init()
    node = rclpy.create_node('vla_io_test')
    node.create_subscription(RobotReference, '/io_test/robot/reference', refs.append, 128)
    node.create_subscription(String, '/io_test/sim/reference/status', lambda m: states.append(json.loads(m.data)), 32)
    pub = node.create_publisher(RobotState, config['state_topic'], qos_profile_sensor_data)
    msg = RobotState()
    msg.robot, msg.source_kind = 'g1', 'simulator'
    msg.joint_names, msg.joint_pos = list(JOINT_NAMES), seed[::-1].tolist()
    msg.joint_vel = np.arange(29, dtype=float).tolist()
    msg.root_quat_wxyz[0] = 1.
    args = [binary, '--config', str(base/'reference.yaml'), '--initial-mode', 'vla',
            '--target', 'simulator', '--body-only', '--vla-config', str(path), '--output-namespace', '/io_test',
            '--retarget-config', str(base/'retarget/gmr.json'), '--no-viewer', '--no-voice-prompts']
    with (out/'node.log').open('w') as log:
        process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 18
            while time.monotonic() < deadline:
                msg.header.stamp = node.get_clock().now().to_msg()
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=.01)
                assert process.poll() is None and not errors, (errors, (out/'node.log').read_text())
                if states and 'field order mismatch' in states[-1]['vla']['error'] and not compatible.is_set():
                    assert not refs and not calls
                    compatible.set()
                if len(calls) >= 2 and refs:
                    assert not refs[-1].hands
                    np.testing.assert_allclose(refs[-1].root_pos_w, [.12, .04, .8], atol=1e-5)
                    np.testing.assert_allclose(refs[-1].joint_pos, seed[::-1], atol=1e-6)
                    return
            raise AssertionError(states[-1] if states else 'No status')
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=5)
            server.shutdown()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main(*sys.argv[1:])
