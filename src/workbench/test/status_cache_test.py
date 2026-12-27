"""Check display freshness and uncached control decisions without robot I/O."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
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


def main(binary):
    with tempfile.TemporaryDirectory(prefix="workbench-cache-") as directory:
        base = Path(directory)
        collections = base / "collections"
        output = collections / "fixture"
        episode = output / "episodes" / "episode_000"
        episode.mkdir(parents=True)

        def write(path, data):
            temp = path.with_suffix(".tmp")
            temp.write_text(json.dumps(data))
            temp.replace(path)

        write(output / "collection.json", {"phase": "collecting", "episodes": [episode.name]})
        write(episode / "session.json", {"complete": False})
        write(base / "collection.json", {"status": "idle", "output": str(output)})
        export_job = base / "export-job"
        export_job.mkdir()
        write(export_job / "status.json", {"phase": "converting", "name": "fixture_20261109"})
        write(base / "export.json", {"status": "running", "pid": 99999999, "identity": "missing",
                                     "export_job": str(export_job)})
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        env, _ = install_test_modules(base / 'workspace')
        env["ROS_DOMAIN_ID"] = str(100 + secrets.randbelow(100))
        server = subprocess.Popen([binary, "--host", "127.0.0.1", "--port", str(port),
                                   "--state-dir", str(base), "--collections-dir", str(collections)], env=env)
        def request(path="/api/status", body=None):
            req = Request(f"http://127.0.0.1:{port}{path}",
                          data=None if body is None else json.dumps(body).encode(),
                          headers={"Content-Type": "application/json"})
            with urlopen(req, timeout=5) as response:
                return json.load(response)

        try:
            deadline = time.monotonic() + 10
            while True:
                try:
                    initial = request()
                    break
                except OSError:
                    if time.monotonic() > deadline:
                        raise
                    time.sleep(.05)
            assert not initial["modules"]["collection"]["active"], initial
            export_module = initial["modules"]["export"]
            assert export_module["status"] == "lost", export_module
            assert export_module["result"]["phase"] == "converting", export_module
            # Concurrent clients receive one coherent, shared snapshot.
            with ThreadPoolExecutor(max_workers=8) as pool:
                snapshots = list(pool.map(lambda _: request(), range(8)))
            assert len({item["unix_ns"] for item in snapshots}) <= 2, snapshots

            stat = Path(f"/proc/{os.getpid()}/stat").read_text()
            start = stat[stat.rfind(")") + 2:].split()[19]
            running = {"pid": os.getpid(), "child_pid": os.getpid(),
                       "identity": f"{os.getpid()}:{start}", "status": "running",
                       "instance_id": "fixture", "output": str(output),
                       "collection_status": {"state": "record", "saved_count": 0}}
            write(base / "collection.json", running)
            # The display still says idle, but a target change must inspect live state.
            try:
                request("/api/target", {"target": "simulator"})
            except HTTPError as error:
                assert error.code == 409
            else:
                raise AssertionError("cached idle display allowed a target change during collection")
            assert request()["modules"]["collection"]["active"]

            # Native recorders do not emit elapsed_s. Read the active attempt's
            # persisted start on each snapshot, not the previous saved episode.
            attempt = output / "episodes" / ".episode_000001.timer"
            attempt.mkdir()
            started = time.time_ns() - 65_000_000_000
            write(attempt / "session.json", {"start_unix_ns": started, "phase": "recording"})
            running["collection_status"].update(attempt_id=attempt.name)
            write(base / "collection.json", running)
            time.sleep(.15)
            first = request()["collection"]["status"]["elapsed_s"]
            assert 65 <= first < 70, first
            time.sleep(.25)
            later = request()["collection"]["status"]["elapsed_s"]
            assert later > first + .15, (first, later)
            write(attempt / "session.json", {"start_unix_ns": started,
                  "end_unix_ns": started + 67_000_000_000, "phase": "saved"})
            time.sleep(.15)
            assert request()["collection"]["status"]["elapsed_s"] == 67
            # A new/discarded attempt must not inherit the prior timer, and
            # unavailable metadata must not fabricate elapsed time.
            running["collection_status"]["attempt_id"] = ".episode_000001.missing"
            write(base / "collection.json", running)
            time.sleep(.15)
            assert request()["collection"]["status"]["elapsed_s"] is None
            running["collection_status"]["attempt_id"] = attempt.name
            write(attempt / "session.json", {"start_unix_ns": time.time_ns()})
            write(base / "collection.json", running)
            time.sleep(.15)
            assert 0 <= request()["collection"]["status"]["elapsed_s"] < 2
            # Stale 'record' status from a dead runner must not keep ticking.
            stopped = dict(running, status="stopped")
            write(base / "collection.json", stopped)
            time.sleep(1.1)
            assert request()["collection"]["status"]["elapsed_s"] is None

            running["collection_status"] = {"state": "idle", "saved_count": 1}
            write(base / "collection.json", running)
            time.sleep(.15)
            assert request()["collection"]["status"]["saved_count"] == 1
            assert request()["collection"]["status"]["elapsed_s"] == 0

            write(episode / "session.json", {"complete": True})
            time.sleep(1.1)
            assert request()["collection"]["episodes"][0]["complete"]
            # A changed episode list bypasses the slower history cache.
            write(output / "collection.json", {"phase": "collecting", "episodes": []})
            time.sleep(.15)
            assert request()["collection"]["episodes"] == []

            # Mutations invalidate both the shared snapshot and the directory cache.
            other = collections / "second"
            other.mkdir()
            write(other / "collection.json", {})
            request("/api/directories", {"parent": str(base), "name": "new_directory"})
            assert "second" in request()["sessions"]

            write(base / "collection.json", {"status": "stopped", "output": str(output)})
            request("/api/target", {"target": "simulator"})
            changed = request()
            assert changed["target"] == "simulator", changed
            assert "simulator" in changed["modules"], changed
            assert not changed["modules"]["collection"]["active"], changed
            # Shutdown must drain a still-open HTTP connection before ROS teardown.
            with socket.create_connection(("127.0.0.1", port), timeout=2) as client:
                client.sendall(b"GET /api/status HTTP/1.1\r\n")
                request()
                server.terminate()
                assert server.wait(timeout=5) == 0
                assert client.recv(1) == b""
        finally:
            if server.poll() is None:
                server.terminate()
                assert server.wait(timeout=5) == 0


if __name__ == "__main__":
    main(sys.argv[1])
