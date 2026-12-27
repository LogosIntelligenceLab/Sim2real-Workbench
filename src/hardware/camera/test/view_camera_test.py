"""Hardware-free checks for the migrated multi-topic camera Viewer."""

import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from urllib.request import urlopen


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "view_camera.py"
SPEC = importlib.util.spec_from_file_location("view_camera", SCRIPT)
view_camera = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = view_camera
SPEC.loader.exec_module(view_camera)


class CameraStreamsTest(unittest.TestCase):
    def test_configurable_capacity_rate_and_topic_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "viewer.yaml"
            path.write_text("""max_previews: 5
preview_fps: 6
preferred_topics: {lab: /rig/zoom}
labels:
  /rig/zoom: {zh-CN: 远景, en: Zoom}
""")
            options = view_camera.load_viewer_config(path, 'lab')
            streams = view_camera.CameraStreams(auto_select=True, **options)
            self.assertEqual(streams.preview_fps_limit, 6)
            self.assertEqual(streams.discovery()['default_topic'], '/rig/zoom')
            self.assertEqual(streams.discovery()['labels']['/rig/zoom']['en'], 'Zoom')
            self.assertIsNone(view_camera.load_viewer_config(path, 'other')['default_topic'])
            for key in ('max_previews', 'preview_fps'):
                for value in ('0', '-1', 'true', '2.5'):
                    path.write_text(f'{key}: {value}')
                    with self.assertRaises(ValueError):
                        view_camera.load_viewer_config(path, 'lab')
        sources = [f'/rig/aux_{i}' for i in range(6)]
        streams.discover(sources)
        for topic in sources[:5]:
            streams.open(topic)
        with self.assertRaises(view_camera.PreviewCapacityError):
            streams.open(sources[-1])
        self.assertEqual(streams.viewers()['preview_client_limit'], 5)
        self.assertEqual(view_camera.CameraStreams().viewers()['preview_client_limit'], 8)

    def test_http_page_lists_all_discovered_topics(self):
        streams = view_camera.CameraStreams(auto_select=True)
        topics = ["/camera/head/image_raw/compressed",
                  "/camera/wrist/image_raw/compressed"]
        streams.discover(topics)
        server = view_camera.CameraWebServer(streams, port=0)
        server.start()
        try:
            host, port = server.address
            with urlopen(f"http://{host}:{port}/topics.json", timeout=2) as response:
                self.assertEqual(json.load(response)["topics"], topics)
            with urlopen(f"http://{host}:{port}/status.json", timeout=2) as response:
                self.assertEqual(json.load(response)["topic"], topics[0])
            with urlopen(f"http://{host}:{port}/", timeout=2) as response:
                page = response.read().decode()
                self.assertIn("搜索相机或话题", page)
                self.assertIn('<dialog id="sources"', page)
                self.assertIn('<dialog id="options"', page)
                self.assertIn('Preview settings', page)
                self.assertNotIn('<footer', page)
                self.assertNotIn('id="topic"', page)
                self.assertIn("stream.mjpg?topic=", page)
        finally:
            server.close()

    def test_multiple_topics_and_client_lifecycle(self):
        streams = view_camera.CameraStreams(auto_select=True)
        streams.discover(["/camera/wrist/image_raw/compressed",
                          "/camera/head/image_raw/compressed"])
        self.assertEqual(streams.discovery()["topics"], [
            "/camera/head/image_raw/compressed",
            "/camera/wrist/image_raw/compressed",
        ])
        head = streams.open("/camera/head/image_raw/compressed")
        wrist = streams.open("/camera/wrist/image_raw/compressed")
        self.assertIs(head, streams.open("/camera/head/image_raw/compressed"))
        head.update(b"\xff\xd8\xffhead\xff\xd9")
        wrist.update(b"\xff\xd8\xffwrist\xff\xd9")
        self.assertNotEqual(head.latest().jpeg, wrist.latest().jpeg)
        streams.close("/camera/head/image_raw/compressed")
        self.assertIn("/camera/head/image_raw/compressed", streams.active())
        streams.close("/camera/head/image_raw/compressed")
        self.assertNotIn("/camera/head/image_raw/compressed", streams.active())
        streams.close("/camera/wrist/image_raw/compressed")
        self.assertEqual(streams.active(), {})


if __name__ == "__main__":
    unittest.main()
