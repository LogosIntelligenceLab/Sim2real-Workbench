"""Check WBC topic readiness in an isolated ROS domain, without robot I/O."""

import json
import os
from pathlib import Path
import secrets
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from urllib.request import Request, urlopen
from isolated_recorder import recorder_overlay


def get_json(url):
    with urlopen(url, timeout=12) as response:
        return json.load(response)


def post_json(url, payload):
    with urlopen(Request(url, data=json.dumps(payload).encode(),
                         headers={"Content-Type": "application/json"}), timeout=12) as response:
        return json.load(response)


def main(binary, root):
    env = os.environ.copy()
    env.update(
        ROS_DOMAIN_ID=str(100 + secrets.randbelow(100)),
        CYCLONEDDS_URI=(
            '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/>'
            '</Interfaces></General></Domain></CycloneDDS>'
        ),
    )
    env.pop("ROS_LOCALHOST_ONLY", None)
    # Set the same domain in this process before rclpy creates its context.
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    os.environ.update({key: env[key] for key in ("ROS_DOMAIN_ID", "CYCLONEDDS_URI")})

    import rclpy
    from robot_interfaces.msg import (
        ControlStatus, HumanBodyReference, PicoBody, RobotAction, RobotReference, VrInput,
    )

    with tempfile.TemporaryDirectory(prefix="workbench-wbc-readiness-") as directory:
        base = Path(directory)
        env = recorder_overlay(base, root, env)
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        server = subprocess.Popen(
            [binary, "--host", "127.0.0.1", "--port", str(port),
             "--state-dir", str(base / "state"),
             "--collections-dir", str(base / "collections")],
            cwd=root, env=env, stdout=subprocess.DEVNULL,
        )
        node = None
        stop = threading.Event()
        publisher_thread = None
        try:
            url = f"http://127.0.0.1:{port}"
            for _ in range(100):
                try:
                    assert get_json(url + "/api/status")["capabilities"]["wbc"]
                    break
                except OSError:
                    time.sleep(.05)
            else:
                raise AssertionError("Workbench server did not start")

            unavailable = get_json(url + "/api/tasks/wbc/readiness")
            assert unavailable["ready"] is False, unavailable
            assert "WBC is not running" in unavailable["reason"], unavailable
            retarget_unavailable = get_json(url + "/api/tasks/retarget/readiness")
            assert retarget_unavailable["ready"] is False, retarget_unavailable
            assert "/pico/body_raw" in retarget_unavailable["reason"], retarget_unavailable

            # This domain has no external modules, even when another domain
            # has a live Workbench workflow on the same host.
            selected = post_json(url + "/api/target", {"target": "simulator", "assembly": "g1"})
            assert selected["assembly"] == "g1", selected
            body_status = get_json(url + "/api/status")
            assert body_status["assembly"] == "g1", body_status
            assert "--body-only" in body_status["modules"]["simulator"]["command"]
            assert "--body-only" in body_status["modules"]["wbc"]["command"]
            assert "simulator.yaml" in " ".join(body_status["modules"]["collection"]["command"])
            assert "--body-only" in body_status["modules"]["collection"]["command"]
            assert "--retarget-hands" not in body_status["modules"]["retarget"]["command"]
            # Episode mode must be able to prepare a recorder before any
            # cameras, headset, Retarget, or WBC topic is publishing.
            started = post_json(url + "/api/tasks/collection/start", {
                "request_id": "recorder-without-inputs", "target": "simulator",
                "assembly": "g1", "scene": "empty", "profile": "sim",
                "session": "no_topics_20261101", "instruction": "Check idle recorder.", "collections_dir": str(base / "collections"),
            })
            assert started["active"] is True, started
            for _ in range(200):
                capture = get_json(url + "/api/status")
                recorder = capture["modules"]["collection"]
                if capture["collection"].get("controllable"):
                    break
                time.sleep(.05)
            else:
                raise AssertionError(f"Recorder did not become ready without topics: {recorder}")
            summary = json.loads((base / "collections/no_topics_20261101/collection.json").read_text())
            assert summary["export_task"] == {"dataset_name": "no_topics_20261101", "instruction": "Check idle recorder."}
            assert capture["collection"]["export_task"] == summary["export_task"]
            topics = summary["profile"]["topics"]
            assert not any(topic.startswith('/sim/hand/') for topic in topics), topics
            assert topics['/sim/reference/status'] == dict(
                required=False, retained=True, type='std_msgs/msg/String'), topics
            assert all('requires_hands' not in spec for spec in topics.values()), topics
            stopped = post_json(url + "/api/tasks/collection/stop", {
                "request_id": "stop-empty-recorder", "instance_id": recorder["instance_id"],
            })
            assert stopped["ok"] is True, stopped
            for _ in range(100):
                if not get_json(url + "/api/status")["modules"]["collection"]["active"]:
                    break
                time.sleep(.05)
            else:
                raise AssertionError("Recorder did not stop")
            selected = post_json(url + "/api/target", {"target": "robot", "assembly": "g1_revo2"})
            assert selected["assembly"] == "g1_revo2", selected
            hand_status = get_json(url + "/api/status")
            assert "--body-only" not in hand_status["modules"]["retarget"]["command"]
            command = hand_status["modules"]["collection"]["command"]
            assert "--body-only" not in command
            assert command[command.index("--robot")+1] == "g1"
            assert command[command.index("--hand")+1] == "revo2"

            rclpy.init()
            node = rclpy.create_node("wbc_readiness_fixture")
            publishers = [
                (node.create_publisher(message, topic, 10), message())
                for message, topic in (
                    (RobotAction, "/robot/action"),
                    (ControlStatus, "/control/status"),
                    (PicoBody, "/pico/body_raw"),
                    (VrInput, "/pico/controllers"),
                    (HumanBodyReference, "/robot/body"),
                    (RobotReference, "/robot/reference"),
                )
            ]

            def publish():
                while not stop.is_set():
                    for publisher, message in publishers:
                        publisher.publish(message)
                    stop.wait(.05)

            publisher_thread = threading.Thread(target=publish, daemon=True)
            publisher_thread.start()
            result = get_json(url + "/api/tasks/wbc/readiness")
            assert result["ready"] is False and "WBC is not running" in result["reason"], result
            assert get_json(url + "/api/tasks/retarget/readiness") == {"ready": True}
            dependencies = get_json(url + "/api/collection/dependencies")
            assert dependencies["ready"] is False, dependencies
            assert "/camera/head_rgb/image_raw/compressed" in dependencies["reason"], dependencies
            assert "/camera/left_wrist_rgb/image_raw/compressed" not in dependencies["reason"], dependencies
            assert "/camera/right_wrist_rgb/image_raw/compressed" not in dependencies["reason"], dependencies
            # Missing cameras are reported for data quality, but the legacy
            # episode workflow still allows the recorder to wait for them.
            started = post_json(url + "/api/tasks/collection/start", {
                "request_id": "robot-recorder-without-cameras", "target": "robot",
                "assembly": "g1_revo2", "scene": "empty", "session": "no_cameras_20261101", "instruction": "Check missing cameras.",
                "collections_dir": str(base / "collections"),
            })
            assert started["active"] is True, started
            for _ in range(200):
                capture = get_json(url + "/api/status")
                recorder = capture["modules"]["collection"]
                if capture["collection"].get("controllable"):
                    break
                assert recorder["status"] not in ("failed", "exited", "lost"), recorder
                time.sleep(.05)
            else:
                raise AssertionError(f"Recorder did not wait for missing cameras: {recorder}")
            stopped = post_json(url + "/api/tasks/collection/stop", {
                "request_id": "stop-robot-recorder", "instance_id": recorder["instance_id"],
            })
            assert stopped["ok"] is True, stopped
        finally:
            stop.set()
            if publisher_thread:
                publisher_thread.join(timeout=2)
            if node:
                node.destroy_node()
                rclpy.shutdown()
            # A failed assertion must not leave this test's detached recorder
            # visible as an external process in the live Workbench.
            recorder_state = base / "state" / "g1" / "simulator" / "collection.json"
            if recorder_state.exists():
                state = json.loads(recorder_state.read_text())
                if (state.get("request_id") == "recorder-without-inputs" and
                        state.get("status") in ("starting", "running", "stopping")):
                    for pid in (state.get("child_pid"), state.get("pid")):
                        if pid:
                            try:
                                os.killpg(pid, signal.SIGINT)
                            except ProcessLookupError:
                                pass
            server.terminate()
            server.wait(timeout=5)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
