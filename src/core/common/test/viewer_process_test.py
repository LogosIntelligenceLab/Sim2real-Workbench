"""Exercise the installed Viewer protocol without ROS, models or devices."""

import asyncio
import json
from pathlib import Path
import socket
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

import zmq
import mujoco
import numpy as np

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from robot_common.viewer.process import serve
from robot_common.viewer.viewer import LiveReferenceMjviser, reference_qpos


class ViewerProtocolTest(unittest.TestCase):
    def test_inference_reset_button_uses_live_instance_and_expiration(self):
        from unittest.mock import MagicMock
        buttons = {}
        gui = MagicMock()
        def add_button(label, **kwargs):
            button = SimpleNamespace(disabled=kwargs.get("disabled", False))
            button.on_click = lambda callback: setattr(button, "callback", callback)
            buttons[label] = button
            return button
        gui.add_button.side_effect = add_button
        gui.add_markdown.return_value = SimpleNamespace(content="")
        commands = []
        viewer = object.__new__(LiveReferenceMjviser)
        viewer.viewer = SimpleNamespace(server=SimpleNamespace(gui=gui))
        viewer._inference_panel = None
        viewer._on_command = commands.append
        viewer._pending_instruction = None
        viewer._inference_stream = ""
        viewer._create_inference_controls({"instruction": "Pick up the pillow."})
        self.assertEqual(list(buttons), ["应用指令", "暂停参考", "恢复参考", "重置推理"])
        reset = buttons["重置推理"]
        reset.callback(None)
        self.assertEqual(commands, [])
        payload = dict(vla={}, stream_id="reference-instance", vla_reset_ready=True,
                       instruction="Pick up the pillow.", epoch=1)
        viewer._update_inference_controls(payload)
        before = time.time_ns()
        reset.callback(None)
        self.assertEqual(len(commands), 1)
        self.assertTrue(commands[0]["reset_vla"])
        self.assertEqual(commands[0]["stream_id"], "reference-instance")
        self.assertTrue(commands[0]["request_id"])
        self.assertGreater(commands[0]["expires_ns"], before)
        self.assertLessEqual(commands[0]["expires_ns"], time.time_ns()+1_000_000_000)
        viewer._update_inference_controls(dict(vla={}, epoch=2))
        self.assertTrue(reset.disabled)
        reset.callback(None)
        self.assertEqual(len(commands), 1)

    def test_named_reference_maps_joints_without_model_order_assumptions(self):
        model = mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
          <body><freejoint/><geom type="sphere" size=".1"/>
            <body><joint name="second"/><geom type="sphere" size=".1"/>
              <body><joint name="first"/><geom type="sphere" size=".1"/></body>
            </body>
          </body></worldbody></mujoco>''')
        pose = reference_qpos(model, dict(joint_names=['first', 'second'],
            joint_pos=[.2, -.3], root_pos_w=[1, 2, .8], root_quat_wxyz=[1, 0, 0, 0]))
        np.testing.assert_array_equal(pose, [1, 2, .8, 1, 0, 0, 0, -.3, .2])
        self.assertEqual(reference_qpos(model, {'qpos': [1, 2, 3]}), [1, 2, 3])

    def test_fingers_and_body_use_independent_joints_and_distal_coupling(self):
        model = mujoco.MjModel.from_xml_string("""<mujoco><worldbody>
          <body><freejoint/><geom type="sphere" size=".1"/>
            <body><joint name="left_index"/><geom type="sphere" size=".05"/>
              <body><joint name="left_tip"/><geom type="sphere" size=".03"/></body></body>
            <body><joint name="wrist"/><geom type="sphere" size=".05"/></body>
            <body><joint name="right_index"/><geom type="sphere" size=".05"/></body>
          </body></worldbody><equality>
          <joint joint1="left_tip" joint2="left_index" polycoef="0 1.155 0 0 0"/>
          </equality></mujoco>""")
        body = dict(joint_names=["wrist"], joint_pos=[-.3],
                    root_pos_w=[0, 0, 1], root_quat_wxyz=[1, 0, 0, 0])
        pose = reference_qpos(model, dict(body, finger_positions={"left_index": .4, "right_index": .8}))
        np.testing.assert_allclose(pose[7:], [.4, .462, -.3, .8])
        neutral = reference_qpos(model, dict(body, finger_positions={"absent_on_custom_model": .8}))
        np.testing.assert_allclose(neutral[7:], [0, 0, -.3, 0])

    def test_client_callback_does_not_reenter_viser_client_lock(self):
        lock = threading.Lock()
        client = SimpleNamespace(client_id=1, camera=SimpleNamespace())
        reset = threading.Event()

        class FakeServer:
            def get_clients(self):
                with lock:
                    return {1: client}

        viewer = object.__new__(LiveReferenceMjviser)
        viewer.viewer = SimpleNamespace(
            server=FakeServer(),
            scene=SimpleNamespace(camera_tracking_enabled=True,
                                  reset_tracking=reset.set),
        )
        viewer._latest_payload = None

        async def connect():
            # Viser invokes user callbacks before releasing this lock.
            with lock:
                await viewer._on_client_connect(client)
            await asyncio.sleep(0)

        thread = threading.Thread(target=lambda: asyncio.run(connect()), daemon=True)
        thread.start()
        thread.join(timeout=2)
        self.assertFalse(thread.is_alive(), "Viewer callback deadlocked Viser")
        self.assertTrue(reset.is_set())

    def test_snapshot_controls_and_shutdown(self):
        frames_seen = []
        received = threading.Event()
        closed = threading.Event()

        class FakeViewer:
            def __init__(self, _config, *, on_reset, on_ground, on_command, port, **_kwargs):
                self.on_reset = on_reset
                self.on_ground = on_ground
                self.on_command = on_command
                self.viewer = SimpleNamespace(
                    server=SimpleNamespace(get_port=lambda: port))

            def render_payload(self, payload):
                frames_seen.append(payload)
                self.on_reset()
                self.on_ground()
                self.on_command({"instruction": "缓慢抬起右手"})
                self.on_command({"paused": True})
                received.set()

            def render_idle(self):
                pass

            def close(self):
                closed.set()

        with tempfile.TemporaryDirectory() as directory:
            endpoint = "ipc://" + str(Path(directory) / "frames")
            context = zmq.Context()
            frames = context.socket(zmq.PUSH)
            frames.setsockopt(zmq.LINGER, 0)
            frames.bind(endpoint)
            parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            parent.settimeout(5)
            config = dict(endpoint=endpoint, mjcf_path="/unused.xml",
                          viewer_track_body_names=[], show_xrobot_frames=True,
                          port=18081, publish_hz=30)
            worker = threading.Thread(target=serve, args=(child, config, FakeViewer))
            worker.start()
            try:
                self.assertEqual(parent.recv(1024), b"ready")
                deadline = time.monotonic() + 3
                while not received.is_set() and time.monotonic() < deadline:
                    frames.send_json({"qpos": [1, 2, 3]})
                    time.sleep(.02)
                self.assertTrue(received.is_set())
                self.assertEqual(parent.recv(1024), b"reset")
                self.assertEqual(parent.recv(1024), b"ground")
                self.assertEqual(json.loads(parent.recv(2048)), {"instruction": "缓慢抬起右手"})
                self.assertEqual(json.loads(parent.recv(2048)), {"paused": True})
                self.assertEqual(frames_seen[-1], {"qpos": [1, 2, 3]})
                parent.sendall(b"stop")
                worker.join(timeout=3)
                self.assertFalse(worker.is_alive())
                self.assertTrue(closed.is_set())
            finally:
                parent.close()
                child.close()
                frames.close(0)
                context.term()


if __name__ == "__main__":
    unittest.main()
