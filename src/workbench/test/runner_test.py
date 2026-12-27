"""Exercise the native detached runner with a fake recorder, never robot I/O."""

import json
from pathlib import Path
import secrets
import socket
import subprocess
import sys
import tempfile
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from workbench_fixture import install_test_modules


FAKE = r"""
import json, sys
status = dict(state='idle', episode_index=0, attempt_id=None, saved_count=0, num_episodes=2)
print(json.dumps(status), flush=True)
for line in sys.stdin:
    action = line.strip()
    if action == 'start':
        status.update(state='record', attempt_id='attempt-0')
    elif action == 'save':
        status.update(state='idle', attempt_id=None, episode_index=1, saved_count=1)
    elif action == 'discard':
        status.update(state='idle', attempt_id=None)
    elif action == 'stop':
        status.update(state='done', attempt_id=None)
    print(json.dumps(status), flush=True)
    if action == 'stop':
        break
"""


def request(path, payload):
    with socket.socket(socket.AF_UNIX) as connection:
        connection.settimeout(5)
        connection.connect(str(path))
        connection.sendall((json.dumps(payload) + "\n").encode())
        response = b""
        while not response.endswith(b"\n"):
            response += connection.recv(4096)
        return json.loads(response)


def main(binary):
    with tempfile.TemporaryDirectory(prefix="workbench-runner-") as directory:
        base = Path(directory)
        workspace = base / "workspace"
        env, _ = install_test_modules(workspace)
        sock = base / "collection.sock"
        state = dict(instance_id="fixture", request_id="launch", token="secret", status="starting")
        spec = dict(root=str(workspace), task="collection", command=[sys.executable, "-u", "-c", FAKE], state=state,
                    state_path=str(base / "collection.json"), log_path=str(base / "log.json"),
                    socket_path=str(sock), lock_path=str(base / "collection.lock"))
        spec_path = base / "spec.json"
        spec_path.write_text(json.dumps(spec))
        runner = subprocess.Popen([binary, "--runner", str(spec_path)], env=env)
        try:
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                current = json.loads((base / "collection.json").read_text()) if (base / "collection.json").exists() else {}
                if sock.exists() and current.get("collection_status", {}).get("state") == "idle":
                    break
                time.sleep(.05)
            else:
                raise AssertionError(f"runner did not start: {current}")
            with socket.socket() as probe:
                probe.bind(("127.0.0.1", 0))
                port = probe.getsockname()[1]
            server_command = [binary, "--host", "127.0.0.1", "--port", str(port),
                              "--state-dir", str(base), "--collections-dir", str(base / "collections")]
            server_env = env.copy()
            server_env.update(ROS_LOCALHOST_ONLY="0", ROS_DOMAIN_ID=str(100 + secrets.randbelow(100)),
                              CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>'
                              '<NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
            for _ in range(2):
                server = subprocess.Popen(server_command, env=server_env)
                try:
                    deadline = time.monotonic() + 5
                    while time.monotonic() < deadline:
                        try:
                            with urlopen(f"http://127.0.0.1:{port}/api/status", timeout=1) as page:
                                status = json.load(page)
                            break
                        except OSError:
                            time.sleep(.05)
                    else:
                        raise AssertionError("web server did not start")
                    assert status["modules"]["collection"]["owned"] is True, status
                    assert status["modules"]["collection"]["active"] is True, status
                    assert status["capabilities"]["wbc"] is True, status
                    assert status["modules"]["wbc"]["status"] == "idle", status
                    # Never launch physical WBC in an automated runner test.
                    assert "simulator" not in status["modules"], status
                    for task in ("wbc", "collection"):
                        assert status["modules"][task]["command"], (task, status)
                    assert status["modules"]["export"]["status"] == "idle", status
                    assert status["conversion_dir"].endswith("/data/teleoperation_data/lerobot"), status
                    for task, expected in (("simulator", 409), ("export", 409)):
                        try:
                            urlopen(Request(f"http://127.0.0.1:{port}/api/tasks/{task}/start",
                                            data=b'{"request_id":"unavailable-check"}',
                                            headers={"Content-Type": "application/json"}), timeout=15)
                        except HTTPError as error:
                            assert error.code == expected, (task, error.code)
                        else:
                            raise AssertionError(f"unavailable task accepted: {task}")
                finally:
                    server.terminate()
                    assert server.wait(timeout=5) == 0
                assert runner.poll() is None, "web server restart stopped the task runner"
            base_request = dict(token="secret", instance_id="fixture", episode_index=0)
            started = request(sock, {**base_request, "request_id": "start-1", "action": "start"})
            assert started["ok"] and started["status"]["state"] == "record", started
            saved = request(sock, {**base_request, "request_id": "save-1", "action": "save", "attempt_id": "attempt-0"})
            assert saved["ok"] and saved["status"]["saved_count"] == 1, saved
            assert request(sock, {**base_request, "request_id": "save-1", "action": "save", "attempt_id": "attempt-0"}) == saved
            stopped = request(sock, {"token": "secret", "request_id": "stop-1", "action": "stop", "episode_index": 1})
            assert stopped["ok"] and stopped["status"]["state"] == "done", stopped
            assert runner.wait(timeout=5) == 0
        finally:
            if runner.poll() is None:
                runner.terminate()
                runner.wait(timeout=5)


if __name__ == "__main__":
    main(sys.argv[1])
    with tempfile.TemporaryDirectory(prefix="workbench-runner-signal-") as directory:
        base = Path(directory)
        marker = base / "signal.txt"
        ready = base / "ready.txt"
        child_code = """import signal,sys,time
def stop(*_):
    open(sys.argv[1], 'w').write('forwarded')
    sys.exit(0)
signal.signal(signal.SIGINT, stop)
open(sys.argv[2], 'w').write('ready')
while True: time.sleep(.1)
"""
        state = dict(instance_id="signal", request_id="launch", token="secret", status="starting")
        (base / ".env").touch()
        spec = dict(root=str(base), task="retarget",
                    command=[sys.executable, "-u", "-c", child_code, str(marker), str(ready)], state=state,
                    state_path=str(base / "retarget.json"), log_path=str(base / "log.json"),
                    socket_path=str(base / "retarget.sock"), lock_path=str(base / "retarget.lock"))
        path = base / "spec.json"
        path.write_text(json.dumps(spec))
        runner = subprocess.Popen([sys.argv[1], "--runner", str(path)])
        try:
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                current = json.loads((base / "retarget.json").read_text()) if (base / "retarget.json").exists() else {}
                if current.get("status") == "running" and ready.exists():
                    break
                time.sleep(.05)
            else:
                raise AssertionError("signal fixture did not start")
            runner.terminate()
            assert runner.wait(timeout=5) == 0
            assert marker.read_text() == "forwarded", "runner did not forward SIGINT to its child"
        finally:
            if runner.poll() is None:
                runner.kill()
                runner.wait(timeout=5)
