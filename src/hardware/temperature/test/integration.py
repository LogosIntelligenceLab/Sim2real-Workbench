"""Exercise the supervisor, ROS hand contract and private voice socket on loopback."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from robot_interfaces.msg import HandCapabilities, HandStatus, HandTelemetry

node, prefix, installed = sys.argv[1:]
os.environ.update(AMENT_PREFIX_PATH=os.pathsep.join([prefix, installed, os.environ["AMENT_PREFIX_PATH"]]),
                  ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID=str(150 + os.getpid() % 50))
os.environ.pop("CYCLONEDDS_URI", None)
with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    sock.settimeout(2)
    sock.bind(tmp + "/voice")
    os.environ.update(XDG_RUNTIME_DIR=tmp, SIM2REAL_VOICE_SOCKET=tmp + "/voice")
    config = root / "service.yaml"
    (root / "hand.yaml").write_text("name: palm\nside: left\ntopic_prefix: /fixture\n")
    values = root / "values"
    values.write_text("71")
    config.write_text("""check_hz: 20
alarm: {repeat_s: 20}
logging: {enabled: false}
sources:
  motors:
    driver: profile
    driver_config: values
    thresholds:
      motor: {warn_above_c: 70, clear_below_c: 60}
      board: {warn_above_c: 80, clear_below_c: 70}
  palm:
    driver: hand_telemetry
    driver_config: hand.yaml
    required: false
    state_timeout_s: 0.5
    observe_only: true
""")
    command = [node, "--robot", "lab", "--config", config, "--provider", "fixture", "--log-dir", root]
    subprocess.run(command + ["--check"], check=True)
    good = config.read_text()
    for bad in (good.replace("70,", "40,"), good.replace("profile", "missing"),
                good.replace("check_hz: 20", "check_hz: wrong"), good.replace("required: false", "required: typo"),
                good.replace("observe_only", "bad_key"), good.replace("palm:", "motors:")):
        config.write_text(bad)
        assert subprocess.run(command + ["--check"]).returncode == 78
    config.write_text(good)
    rclpy.init()
    ros = rclpy.create_node("thermal_fixture")
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    caps = ros.create_publisher(HandCapabilities, "/fixture/capabilities", retained)
    status = ros.create_publisher(HandStatus, "/fixture/status", retained)
    data = ros.create_publisher(HandTelemetry, "/fixture/telemetry", qos_profile_sensor_data)
    cap = HandCapabilities(robot="lab", name="palm", side="left", stream_id="current")
    hand = HandStatus(name="palm", connected=True, stream_id="current")
    frame = HandTelemetry(name="palm", stream_id="old", temperature_sensors=["finger"], temperature_c=[41.5])
    proc = subprocess.Popen(command)
    snapshot = root / "sim2real-temperature.json"

    def wait(predicate, advance=True):
        end = time.monotonic() + 7
        sources = {}
        while time.monotonic() < end:
            assert proc.poll() is None
            hand.last_feedback_monotonic_ns = time.monotonic_ns()
            caps.publish(cap)
            status.publish(hand)
            if advance:
                frame.sequence += 1
            data.publish(frame)
            time.sleep(.04)
            if snapshot.is_file():
                sources = json.loads(snapshot.read_text())["sources"]
                if predicate(sources["motors"], sources["palm"]):
                    return
        raise AssertionError(sources)

    def event(name):
        msg = json.loads(sock.recv(2048))
        assert msg["event"] == "temperature." + name and msg["args"]["source"] == "motors", msg

    try:
        wait(lambda m, h: m["state"] == "online" and m["components"][0]["alarm"] and h["state"] == "unsupported")
        event("high")
        cap.supported_feedback = ["temperature"]
        wait(lambda m, h: h["state"] == "unavailable" and data.get_subscription_count())
        frame.stream_id = "current"
        values.write_text("65")
        wait(lambda m, h: h["state"] == m["state"] == "online" and h["components"][0]["celsius"] == [41.5]
             and m["components"][0]["celsius"][0] == 65 and m["components"][0]["alarm"])
        values.write_text("59")
        wait(lambda m, h: m["state"] == "online" and not m["components"][0]["alarm"])
        event("clear")
        wait(lambda m, h: h["state"] == "unavailable" and "timestamp" in h["error"], False)
        values.write_text("-2")
        wait(lambda m, h: h["state"] == "online" and m["state"] == "unavailable" and "components" not in m)
        event("source_interrupted")
        values.write_text("-1")
        wait(lambda m, h: h["state"] == "online" and m["state"] == "failed")
        values.write_text("41")
        wait(lambda m, h: h["state"] == m["state"] == "online")
        event("clear")
        cap.robot = "different"
        wait(lambda m, h: h["state"] == "unavailable" and "identity" in h["error"])
    finally:
        proc.terminate()
        proc.wait(timeout=4)
        ros.destroy_node()
        rclpy.shutdown()
        sock.close()
    assert not snapshot.exists()
    assert Path(str(values) + ".closed").is_file()
