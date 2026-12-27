"""Exercise the installed protocol without opening DDS or a physical speaker."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "scripts/test"))
from voice_fixture import HARDWARE, voice_fixture


def wait(check):
    deadline = time.monotonic() + 5
    while not check():
        if time.monotonic() > deadline:
            raise AssertionError("voice service timeout")
        time.sleep(.02)


class ServiceTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.path = str(self.root / "voice.sock")
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.addCleanup(self.socket.close)

    def send(self, event, args=None, robot="lab", age=0):
        data = dict(robot=robot, event=event, args=args or {},
                    mono_ms=time.monotonic_ns() // 1_000_000 - age)
        self.socket.sendto(json.dumps(data).encode(), self.path)

    def status(self):
        return json.loads(Path(self.path + ".json").read_text())

    def test_reject_invalid_provider_and_incomplete_overlay(self):
        config = self.root / "voice.yaml"
        command = [sys.executable, HARDWARE / "voice/voice_node", "--robot", "lab",
                   "--config", config, "--language-file", self.root / "language.json"]
        high, low = self.root / "high", self.root / "low"
        for prefix in (high, low):
            marker = prefix / "share/ament_index/resource_index/packages/fixture"
            marker.parent.mkdir(parents=True)
            marker.touch()
        driver = low / "lib/fixture/speaker"
        driver.parent.mkdir(parents=True)
        driver.symlink_to(HARDWARE / "examples/demo_bot/demo_voice")
        env = dict(os.environ, SIM2REAL_VOICE_SOCKET=self.path, AMENT_PREFIX_PATH=f"{high}:{low}")
        for name in ("fixture/speaker", "/bin/sh", "pkg/../speech", "a/subdir/driver", ""):
            config.write_text(json.dumps({"driver": name}))
            result = subprocess.run(command, env=env, capture_output=True, timeout=3)
            self.assertEqual(result.returncode, 78, result)
            self.assertFalse(Path(self.path).exists())

    def test_driver_config_passthrough(self):
        driver = self.root / "configured"
        driver.write_text(f"#!{sys.executable}\n" + """
import json, sys
from pathlib import Path
assert sys.argv[1:3] == ["--stream", "--config"]
assert Path(sys.argv[3]).read_text() == "device: mock"
print("READY", flush=True)
for line in sys.stdin:
    print(json.loads(line)["text"], file=sys.stderr, flush=True)
    print("OK", flush=True)
""")
        (self.root / "custom.yaml").write_text("device: mock")
        with voice_fixture(self.root, "lab", driver=driver, settings={"driver_config": "custom.yaml"}) as (_, log):
            self.send("reference.calibrated")
            wait(lambda: "地面已校准。" in log.read_text())

    def test_queue_language_and_alarm(self):
        driver = self.root / "delay"
        driver.write_text(f"#!{sys.executable}\n" + '''
import json, time, sys
print("READY", flush=True)
for line in sys.stdin:
    item = json.loads(line)
    print(item["language"], item["text"], file=sys.stderr, flush=True)
    if item["text"] == "采集就绪。":
        time.sleep(.65)
    print("OK", flush=True)
''')
        with voice_fixture(self.root, "lab", driver=driver, settings={"queue_limit": 5}) as (env, log):
            self.send("record.ready")
            wait(lambda: "采集就绪。" in log.read_text())
            self.send("record.start", {"count": 4})
            self.send("record.start", {"count": 4})
            self.send("reference.paused")
            self.send("reference.resumed")
            self.send("wbc.tracking", {"paused": True})
            self.send("record.discarded", age=4450)
            self.send("temperature.high", {"source": "body", "joint": {"zh-CN": "左膝", "en": "left knee"}, "degrees": 82})
            self.send("temperature.source_interrupted", {"source": "hand", "device": {"zh-CN": "手", "en": "hand"}})
            self.send("temperature.clear", {"source": "hand"})
            (self.root / "language.json").write_text('{"language":"en"}')
            wait(lambda: self.status()["sent"] >= 4)
            lines = log.read_text().splitlines()
            self.assertEqual(lines, ["zh-CN 采集就绪。", "en High temperature. left knee, 82 degrees Celsius.",
                                     "en Resumed.", "en Entering teleoperation mode. Tracking paused."])
            self.assertEqual(self.status()["language"], "en")
            last = self.status()["last_sent"]
            self.assertEqual((last["event"], last["language"], last["text"]),
                             ("wbc.tracking", "en", "Entering teleoperation mode. Tracking paused."))
            self.send("record.start", {"count": 4})
            wait(lambda: "en Recording episode 4." in log.read_text())
            self.assertEqual(Path(self.path).stat().st_mode & 0o077, 0)
            self.assertEqual(self.status()["driver"], "fixture/speaker")

    def test_invalid_and_restart(self):
        with voice_fixture(self.root, "lab") as (env, log):
            for payload in (b"broken", b"{}", b"x" * 3000):
                self.socket.sendto(payload, self.path)
            self.send("unknown")
            self.send("record.start")
            self.send("temperature.high", {"joint": "bad", "degrees": 99})
            self.send("record.saved", robot="other")
            self.send("record.saved", age=6000)
            self.send("record.saved", age=-10000)
            self.send("record.saved")
            wait(lambda: self.status()["sent"] == 1)
            self.assertEqual(self.status()["dropped"], 9)
            self.assertEqual(log.read_text().splitlines(), ["已保存。"])
            env["AMENT_PREFIX_PATH"] = str(self.root / "provider") + os.pathsep + env["AMENT_PREFIX_PATH"]
            duplicate = subprocess.run([sys.executable, HARDWARE / "voice/voice_node", "--robot", "lab",
                                        "--provider", "fixture/speaker", "--config", self.root / "voice.yaml",
                                        "--language-file", self.root / "language.json"], env=env, capture_output=True)
            self.assertIn(b"BlockingIOError", duplicate.stderr)
            self.send("record.ready")
            wait(lambda: self.status()["sent"] == 2)
        self.assertFalse(Path(self.path).exists())
        with voice_fixture(self.root, "lab") as (_, log):
            self.send("record.discarded")
            wait(lambda: "已丢弃。" in log.read_text())

    def test_driver_recovery_and_clear(self):
        driver = self.root / "fault"
        driver.write_text(f"#!{sys.executable}\n" + '''
import json, sys, time
from pathlib import Path
print("READY", flush=True)
marker = Path(__file__).with_suffix(".once")
for line in sys.stdin:
    if not marker.exists():
        marker.touch()
        time.sleep(2)
    print(json.loads(line)["text"], file=sys.stderr, flush=True)
    print("OK", flush=True)
''')
        with voice_fixture(self.root, "lab", driver=driver,
                           settings={"response_timeout_s": .3, "retry_s": .1}) as (_, log):
            self.send("temperature.unavailable")
            wait(lambda: (self.root / "provider/lib/fixture/speaker.once").exists())
            self.send("temperature.clear")
            self.send("record.done", {"count": 8})
            wait(lambda: "采集完成，共8条。" in log.read_text())
            self.assertNotIn("温度数据未就绪", log.read_text())
            self.assertEqual(self.status()["failures"], 1)
            (self.root / "provider/lib/fixture/speaker.once").unlink()
            self.send("temperature.interrupted")
            wait(lambda: "温度监测中断" in log.read_text())
            self.assertEqual(self.status()["failures"], 2)


if __name__ == "__main__":
    unittest.main()
