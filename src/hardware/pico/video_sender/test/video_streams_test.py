"""Exercise configurable channels, the protocol and live switching entirely on loopback."""
import contextlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from check_video_sender import receive, send_status


def free_ports():
    with socket.socket() as data, socket.socket() as control:
        for sock in (data, control):
            sock.bind(("127.0.0.1", 0))
        return data.getsockname()[1], control.getsockname()[1]


def request(port, update=None):
    endpoint = "/health" if update is None else "/source"
    body = None if update is None else json.dumps(update).encode()
    with urllib.request.urlopen(f"http://127.0.0.1:{port}{endpoint}", data=body, timeout=2) as result:
        return json.load(result)


def exercise(sender, folder):
    port, control = free_ports()
    ids = [f"lens_{i}" for i in range(8)]
    path = folder / "streams.yaml"
    for invalid in ("streams: {}", "streams: {x: {topic: relative}}",
                    "streams: {x: {topic: /a, fps: 0}}", "streams: {x: {topic: /a, view: left_half}}",
                    "streams: {x: {topic: /a, typo: 1}}", "streams: {x: {topic: /a, topic: /b}}",
                    "streams: {x: {topic: /a}, x: {topic: /b}}",
                    "streams: {x: {topic: /a}}\ndefault_camera: missing"):
        path.write_text(invalid)
        assert subprocess.run([sender, "--config", path, "--check"], capture_output=True).returncode == 1
    path.write_text(f"host: 127.0.0.1\nport: {port}\ncontrol_port: {control}\ndefault_camera: lens_2\nstreams:\n" +
                    "".join(f"  {cam}: {{topic: /bench/old, fps: {15+i}}}\n" for i, cam in enumerate(ids)))
    subprocess.run([sender, "--config", path, "--check"], check=True)
    node = rclpy.create_node("video_stream_test")
    stop = threading.Event()
    pubs = [node.create_publisher(CompressedImage, "/bench/" + name, qos_profile_sensor_data)
            for name in ("old", "new")]
    # Distinct JPEG headers exercise passthrough without a codec dependency.
    samples = [bytes.fromhex("ff d8 ff c0 00 0b 08 00 20 00") + bytes([w]) +
               bytes.fromhex("03 01 00 00 ff d9") for w in (64, 96)]

    def publish():
        while not stop.wait(.025):
            for pub, data in zip(pubs, samples):
                pub.publish(CompressedImage(format="jpeg", data=data))

    worker = threading.Thread(target=publish)
    proc = subprocess.Popen([sender, "--config", path])
    worker.start()
    try:
        for _ in range(80):
            try:
                health = request(control)
                break
            except urllib.error.URLError:
                assert proc.poll() is None
                time.sleep(.05)
        else:
            raise AssertionError("control listener unavailable")
        assert health["default_camera"] == ids[2] and health["available_cameras"] == ids
        with socket.create_connection(("127.0.0.1", port), timeout=2) as discovery:
            send_status(discovery, {"protocol": 2, "codec": "jpeg", "list_cameras": True})
            kind, data = receive(discovery)
            assert kind == 1 and json.loads(data) == {
                "protocol": 2, "codec": "jpeg", "available_cameras": ids, "default_camera": ids[2]}
            assert not discovery.recv(1)
        def topic_catalog():
            with socket.create_connection(("127.0.0.1", port), timeout=3) as query:
                send_status(query, {"protocol": 2, "codec": "jpeg", "list_cameras": True, "include_topics": True})
                kind, data = receive(query)
                assert kind == 1
                result = json.loads(data)
                return dict(zip(result["available_cameras"], result["topics"], strict=True))

        for _ in range(60):
            sources = topic_catalog()
            if "/bench/new" in sources.values():
                break
            time.sleep(.05)
        assert list(sources)[:8] == ids and list(sources.values()) == ["/bench/old"] * 8 + ["/bench/new"]
        dynamic_id = list(sources)[-1]
        assert not any(pub.get_subscription_count() for pub in pubs)
        assert not any(cam["received"] for cam in request(control)["cameras"].values())
        with contextlib.ExitStack() as stack:
            def connect(index, changed=False):
                sock = stack.enter_context(socket.create_connection(("127.0.0.1", port), timeout=4))
                hello = {"protocol": 2, "codec": "jpeg"}
                if index != 2:
                    hello["camera_id"] = ids[index]
                send_status(sock, hello)
                kind, data = receive(sock)
                conf = json.loads(data)
                assert kind == 1 and conf["available_cameras"] == ids
                assert conf["camera_id"] == ids[index] and conf["fps"] == 15 + index
                assert conf["source"] == ("/bench/new" if changed else "/bench/old")
                send_status(sock, {"session": conf["session"], "ready": True})
                assert receive(sock) == (2, samples[int(changed)])
                return sock

            clients = [connect(i) for i in range(len(ids))]
            with socket.create_connection(("127.0.0.1", port), timeout=4) as dynamic:
                send_status(dynamic, {"protocol": 2, "codec": "jpeg", "camera_id": dynamic_id})
                kind, data = receive(dynamic)
                conf = json.loads(data)
                assert kind == 1 and conf["source"] == "/bench/new" and conf["camera_id"] == dynamic_id
                send_status(dynamic, {"session": conf["session"], "ready": True})
                assert receive(dynamic) == (2, samples[1])
            for _ in range(50):
                if pubs[1].get_subscription_count() == 0:
                    break
                time.sleep(.05)
            assert not pubs[1].get_subscription_count()
            assert topic_catalog() == sources
            for invalid in ({"camera_id": dynamic_id, "topic": "/a"}, {"camera_id": "missing", "topic": "/a"}, {"topic": "/bad//topic"},
                            {"camera_id": ids[7], "topic": "/a", "view": "left_half"},
                            {"camera_id": ids[7], "topic": "/a", "message_type": "raw"}):
                try:
                    request(control, invalid)
                except urllib.error.HTTPError as error:
                    assert error.code == 400
                else:
                    raise AssertionError(f"accepted invalid update {invalid}")
            for i in (7, 2):
                change = {"topic": "/bench/new"}
                if i != 2:
                    change["camera_id"] = ids[i]
                response = request(control, change)
                assert response["camera_id"] == ids[i] and response["generation"] == 1
                assert request(control, change)["generation"] == 1
                while clients[i].recv(65536):
                    pass
                clients[i] = connect(i, changed=True)
                assert receive(clients[0]) == (2, samples[0])
            assert list(topic_catalog()) == ids
            final = request(control)["cameras"]
            for i, cam in enumerate(ids):
                assert final[cam]["generation"] == int(i in (2, 7))
                assert final[cam]["clients"] == 1 and final[cam]["sent"] > 0
    finally:
        stop.set()
        worker.join()
        proc.send_signal(signal.SIGTERM)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise
        node.destroy_node()
    assert proc.returncode == 0


if __name__ == "__main__":
    os.environ.update(ROS_DOMAIN_ID="182", ROS_LOCALHOST_ONLY="1")
    os.environ.pop("CYCLONEDDS_URI", None)
    rclpy.init(args=[])
    try:
        with tempfile.TemporaryDirectory() as temp:
            exercise(sys.argv[1], Path(temp))
    finally:
        rclpy.shutdown()
