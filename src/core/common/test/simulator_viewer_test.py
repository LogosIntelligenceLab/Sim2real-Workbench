"""User controls must survive delayed native simulator snapshots."""

import asyncio
from contextlib import nullcontext
from pathlib import Path
import queue
import socket
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from robot_common.viewer.simulator import serve


class Input:
    def __init__(self, value):
        self._value = value
        self.callbacks = []

    def on_update(self, callback):
        self.callbacks.append(callback)

    @property
    def value(self):
        return self._value

    @value.setter
    def value(self, value):
        self._value = value
        self.notify(None)

    def notify(self, client_id):
        for callback in self.callbacks:
            asyncio.run(callback(SimpleNamespace(client_id=client_id, target=self)))

    def click(self, value):
        self._value = value
        self.notify(1)


class Frames:
    def __init__(self):
        self.incoming = queue.Queue()
        self.processed = None

    def poll(self, *_args):
        if self.processed is not None:
            self.processed.set()
            self.processed = None
        try:
            self.payload, action, self.processed = self.incoming.get(timeout=.02)
        except queue.Empty:
            return False
        if action is not None:
            action()
        return True

    def recv_json(self):
        return self.payload

    def setsockopt(self, *_args):
        pass

    def connect(self, *_args):
        pass

    def close(self, *_args):
        pass


class SimulatorViewerTest(unittest.TestCase):
    def test_clicks_survive_stale_frames_and_external_controls_still_sync(self):
        enabled, length = Input(True), Input(.6)
        gui = MagicMock()
        gui.add_button.return_value.update_timestamp = 0
        gui.add_folder.side_effect = lambda *_args: nullcontext()
        gui.add_checkbox.return_value = enabled
        gui.add_slider.return_value = length
        viewer = MagicMock()
        viewer.server.gui = gui
        viewer.server.get_port.return_value = 18080
        viewer.has_clients.return_value = False
        frames = Frames()
        context = MagicMock()
        context.socket.return_value = frames
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        parent.settimeout(2)
        errors = []

        def frame(state, action=None):
            done = threading.Event()
            frames.incoming.put((dict(qpos=[], qvel=[], ctrl=[],
                                     elastic_band=dict(enabled=state[0], length=state[1])),
                                 action, done))
            self.assertTrue(done.wait(2), str(errors))

        with tempfile.TemporaryDirectory() as directory:
            model = Path(directory) / "model.xml"
            model.write_text('<mujoco><worldbody><geom type="sphere" size=".1"/></worldbody></mujoco>')

            def run():
                try:
                    serve(child, dict(model=str(model), port=18080,
                                      endpoint="unused", scene="empty"))
                except Exception as exc:
                    errors.append(exc)

            with patch("robot_common.viewer.simulator.MjviserMujocoViewer", return_value=viewer), \
                    patch("robot_common.viewer.simulator.zmq.Context", return_value=context):
                worker = threading.Thread(target=run, daemon=True)
                worker.start()
                try:
                    self.assertEqual(parent.recv(1024), b"ready")
                    # The user unchecks Enabled while waiting for a frame that
                    # still says enabled. Previously that frame erased the click.
                    frame((True, .6), lambda: enabled.click(False))
                    self.assertFalse(enabled.value)
                    self.assertEqual(parent.recv(1024), b"elastic:0:0.60")
                    frame((True, .6))
                    self.assertFalse(enabled.value)
                    frame((False, .6))

                    # A new click replaces an unacknowledged request, including
                    # length edits. Delayed states cannot put the old values back.
                    frame((False, .6), lambda: enabled.click(True))
                    self.assertEqual(parent.recv(1024), b"elastic:1:0.60")
                    frame((False, .6), lambda: length.click(.8))
                    self.assertEqual(parent.recv(1024), b"elastic:1:0.80")
                    self.assertTrue(enabled.value)
                    self.assertEqual(length.value, .8)
                    frame((True, .8))

                    # HTTP control changes still reach the GUI after the ack;
                    # programmatic GUI updates must not send commands back.
                    frame((False, .9))
                    self.assertFalse(enabled.value)
                    self.assertEqual(length.value, .9)
                    parent.settimeout(.1)
                    with self.assertRaises(socket.timeout):
                        parent.recv(1024)
                finally:
                    parent.sendall(b"stop")
                    worker.join(2)
                    parent.close()
                    child.close()
                self.assertFalse(worker.is_alive())
                self.assertEqual(errors, [])
                viewer.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
