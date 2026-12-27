"""Recorder selection, topic filtering, persistence and resume in an isolated Workbench."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import yaml
from isolated_configs import config_workspace


def main(binary, root):
    with tempfile.TemporaryDirectory(prefix="recording-selection-") as directory:
        base = Path(directory)
        root = config_workspace(Path(root).resolve(), base)
        local = root / "configs/local/g1/recorder.yaml"
        local.parent.mkdir(parents=True)
        config = yaml.safe_load((root / "configs/robots/g1/recorder.yaml").read_text())
        config["profiles"]["default"]["label"] = "Local capture"
        config["topics"]["/local/example"] = {"type": "std_msgs/msg/String", "required": False}
        local.write_text(yaml.safe_dump(config))
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        env = dict(os.environ, SIM2REAL_WORKSPACE=root, SIM2REAL_SIM_VOICE_SOCKET="off", ROS_DOMAIN_ID="181", ROS_LOCALHOST_ONLY="1")
        env.pop("CYCLONEDDS_URI", None)
        server = subprocess.Popen([binary, "--host", "127.0.0.1", "--port", str(port),
                                   "--state-dir", str(base / "state"), "--collections-dir", str(base / "raw")],
                                  env=env)

        def api(path="/api/status", body=None):
            data = None if body is None else json.dumps(body).encode()
            req = Request(f"http://127.0.0.1:{port}{path}", data, {"Content-Type": "application/json"})
            with urlopen(req, timeout=10) as result:
                return json.load(result)

        def reject(*args):
            try:
                api(*args)
            except HTTPError as exc:
                assert exc.code == 409
                return
            raise AssertionError(args)

        try:
            deadline = time.monotonic() + 10
            while True:
                try:
                    api()
                    break
                except OSError:
                    assert server.poll() is None and time.monotonic() < deadline
                    time.sleep(.1)
            endpoint = "/api/collection/config"
            for target, assembly in (("robot", "g1_revo2"), ("simulator", "g1_revo2"),
                                     ("robot", "g1"), ("simulator", "g1")):
                choice = dict(target=target, assembly=assembly)
                api("/api/target", choice)
                state = api()
                assert state["recorder_preset"] == "default"
                assert state["recorder_presets"]["default"]["label"] == "Local capture"
                assert "no_camera" in state["recorder_presets"]
                reject(endpoint, dict(choice, config="../robot.yaml"))
                reject(endpoint, dict(choice, assembly="unknown", config="no_camera"))
                api(endpoint, dict(choice, config="no_camera"))
                selected = api()
                assert selected["recorder_preset"] == "no_camera"
                command = selected["modules"]["collection"]["command"]
                assert ("--voice-prompts" in command) == (target == "robot")
                if target == "simulator":
                    assert "--no-voice-prompts" in selected["modules"]["retarget"]["command"]
                    assert "--voice-prompts" not in selected["modules"]["wbc"]["command"]
                    assert not selected["capabilities"]["voice"]
                profile = json.loads(Path(command[command.index("--config") + 1]).read_text())
                topics = profile["topics"]
                assert "/local/example" in topics
                assert not any(name.startswith(("/camera/", "/sim/camera/")) for name in topics)
                assert "/robot/reference" in topics and profile["ros_domain_id"] == 181
                prefix = "/sim" if target == "simulator" else ""
                assert (prefix + "/hand/left/state" in topics) == assembly.endswith("_revo2")
                if assembly == "g1_revo2":
                    assert profile["asset"] == "g1_29dof_revo2"
            choice = dict(target="robot", assembly="g1_revo2")
            api("/api/target", choice)
            selected = api()
            assert selected["recorder_preset"] == "no_camera"
            command = selected["modules"]["collection"]["command"]
            profile = json.loads(Path(command[command.index("--config") + 1]).read_text())
            session = base / "raw/test_20260101"
            (session / "episodes").mkdir(parents=True)
            manifest = session / "collection.json"
            manifest.write_text(json.dumps(dict(format="raw_ros_episodes_v2", profile=profile,
                                                saved_count=1, episodes=["episodes/episode_000000"])))
            saved = manifest.read_bytes()
            resume = "/api/collection/validate?session=test_20260101&resume=true"
            assert api(resume) == {"output": str(session), "saved_count": 1}
            api(endpoint, dict(choice, config="default"))
            reject(resume)
            assert manifest.read_bytes() == saved
            api(endpoint, dict(choice, config="no_camera"))
            assert api(resume)["output"] == str(session)
            choice = dict(target="simulator", assembly="g1")
            api("/api/target", choice)
            state = base / "state/g1/simulator/collection.json"
            stat = Path(f"/proc/{os.getpid()}/stat").read_text()
            ticks = stat[stat.rfind(")") + 2:].split()[19]
            state.write_text(json.dumps(dict(status="running", pid=os.getpid(),
                                             identity=f"{os.getpid()}:{ticks}", started_unix_s=int(time.time()))))
            reject(endpoint, dict(choice, config="default"))
        finally:
            server.terminate()
            server.wait(timeout=10)


if __name__ == "__main__":
    main(*sys.argv[1:])
