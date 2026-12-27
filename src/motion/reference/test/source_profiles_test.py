"""Run both model-free source profiles in an isolated ROS domain."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import yaml

os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="195")
os.environ.pop("CYCLONEDDS_URI", None)

import rclpy
from robot_interfaces.msg import HumanBodyReference, RobotReference
from std_msgs.msg import String


def check(args, error=None):
    result = subprocess.run([*args, "--check"], capture_output=True, text=True, timeout=15)
    if error:
        assert result.returncode != 0 and error in result.stderr, result
    else:
        assert result.returncode == 0, result


def exercise(command, mode):
    ns = "/profiles_" + mode
    node = rclpy.create_node("verify" + ns[1:])
    refs, humans, status = [], [], []
    node.create_subscription(RobotReference, ns + "/robot/reference", refs.append, 64)
    node.create_subscription(HumanBodyReference, ns + "/robot/body", humans.append, 64)
    node.create_subscription(String, ns + "/sim/reference/status",
                             lambda m: status.append(json.loads(m.data)), 8)
    proc = subprocess.Popen([*command, "--output-namespace", ns])
    try:
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            assert proc.poll() is None, proc.returncode
            if len(refs) >= 40 and status and (mode == "planner" or len(humans) >= 8):
                break
        assert len(refs) >= 40 and status, (len(refs), status[-1:])
        assert status[-1]["supported_modes"] == [mode]
        assert not status[-1]["handover_supported"]
        assert not any(status[-1][field] for field in
                       ("error", "candidate_error", "planner_error", "retarget_error")), status[-1]
        publishers = node.get_publishers_info_by_topic(ns + "/robot/reference")
        assert len(publishers) == 1
        assert node.count_publishers(ns + "/robot/body") == int(mode == "retarget")
        # A parallel Workbench may monitor these global topics in this domain.
        # Only the node publishing this profile must have no live inputs.
        publisher = publishers[0]
        for topic in ("/pico/body_raw", "/pico/controllers", "/human/body_input"):
            assert not any((s.node_name, s.node_namespace) ==
                           (publisher.node_name, publisher.node_namespace)
                           for s in node.get_subscriptions_info_by_topic(topic)), topic
        assert len({m.stream_id for m in refs}) == 1
        assert all(m.asset == "g1_29dof" and len(m.joint_pos) == 29
                   and all(math.isfinite(j) for j in m.joint_pos) and not m.hands for m in refs)
        assert all(a.sample_timestamp_ns < b.sample_timestamp_ns and a.sequence < b.sequence
                   for a, b in zip(refs, refs[1:]))
        if mode == "retarget":
            assert len(humans) >= 8
            assert all(m.header.frame_id == "file_aligned_z_up" and
                       json.loads(m.configuration_json)["input_kind"] == "human_body_z_up_v1"
                       and m.stream_id == refs[0].stream_id for m in humans)
            assert humans[-1].source_sequence > humans[0].source_sequence
        else:
            assert not humans
            assert math.isclose(refs[-1].root_pos_w[2], 0.7570216, abs_tol=1e-5)
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=5)
        node.destroy_node()


def main(binary, root):
    configs = Path(root).resolve() / "configs"
    manifest = json.loads(subprocess.check_output([binary, "--describe"]))
    assert manifest["schema_version"] == 1
    assert {"vr", "body", "file"} <= set(manifest["input_sources"])
    assert {"ik", "gmr"} <= set(manifest["retarget"])
    modes = manifest["retarget_height_modes"]
    assert set(modes) == set(manifest["retarget"])
    assert modes["ik"] == modes["gmr"] == "optional"
    if "umr" in modes:
        assert modes["umr"] == "none"
    assert "g1_reference_replay_v1" in manifest["planner"]
    assert set(manifest["input_capabilities"]) == set(manifest["input_sources"])
    assert manifest["input_capabilities"]["body"]["topic"] == "/human/body_input"
    assert set(manifest["hybrid_retarget"]) == set(manifest["retarget"])
    assert all(manifest["hybrid_robots"][b] == ["g1"] for b in manifest["retarget"])
    assert set(manifest["retarget_assets"]) == {"umr"}.intersection(manifest["retarget"])
    for adapter in ("vla", "python"):
        assert isinstance(manifest[adapter], bool)
    base = [binary, "--target", "simulator", "--no-viewer", "--no-voice-prompts"]
    planner = [*base, "--config", configs.parent / "src/motion/reference/test/fixtures/g1/reference.yaml",
               "--retarget-config", configs / "missing.json"]
    clip = configs.parent / "src/motion/reference/examples/g1/human_standing.json"
    body = [*base, "--config", configs / "robots/g1/reference.yaml", "--input-source", "file",
            "--retarget-config", configs / "robots/g1/retarget/gmr.json", "--human-file", clip]
    check(planner)
    # Resolve both provider-owned configurations from the installation.
    check([*base, "--initial-mode", "retarget"])
    check([*base, "--hand", "none"])
    check([*base, "--hand", "revo2"])
    check([*base, "--hand", "none", "--retarget-hands"], "Conflicting")
    check([*base, "--robot", "g1", "--hand", "missing"], "Unknown hand assembly")
    check([*base, "--initial-mode", "planner", "--planner-only",
           "--planner-config", configs.parent / "src/motion/planner/examples/g1/replay.yaml"])
    check([*planner, "--target", "robot"], "forbids this target")
    check([*base, "--config", configs / "robots/g1/reference.yaml",
           "--initial-mode", "retarget+planner", "--planner-config",
           configs.parent / "src/motion/planner/examples/g1/replay.yaml"], "Hybrid requires a compatible G1")
    # No default trajectory or model is required to initialize inference.
    for mode in ("vla", "python"):
        check([*base, "--config", configs / "robots/g1/reference.yaml", "--initial-mode", mode,
               "--planner-config", configs / "missing.yaml", "--body-only"],
              None if manifest[mode] else "Disabled Reference adapter")
    check([*planner, "--retarget-hands"], "Planner-only")
    check(body, "body-only")
    body.append("--body-only")
    check(body)
    check([*body, "--target", "robot"], "simulated")
    with tempfile.TemporaryDirectory() as directory:
        # Stale ament entries must not advertise absent or incompatible plugins.
        overlay = Path(directory)
        (overlay / "lib").mkdir()
        families = {"robot_planner": "planner", "robot_retarget": "retarget", "robot_reference": "vla_backends",
                    "robot_hand_mapping": "hand_mappers"}
        for family in families:
            index = overlay / "share/ament_index/resource_index" / (family + "_backends")
            index.mkdir(parents=True)
            (index / "removed").write_text("1")
            (index / "obsolete").write_text("0")
            (overlay / "lib" / f"lib{family}_backend_obsolete.so").touch()
        env = dict(os.environ, AMENT_PREFIX_PATH=directory + os.pathsep + os.environ["AMENT_PREFIX_PATH"])
        filtered = json.loads(subprocess.check_output([binary, "--describe"], env=env))
        for key in families.values():
            assert filtered[key] == manifest[key], filtered
        # Discovery and missing-height checks must not load the plugin library.
        registry = overlay / "share/ament_index/resource_index"
        (registry / "robot_retarget_backends/lab_solver").write_text("1")
        (overlay / "lib/librobot_retarget_backend_lab_solver.so").touch()
        def discovered_height():
            info = json.loads(subprocess.check_output([binary, "--describe"], env=env))
            return info["retarget_height_modes"]["lab_solver"]

        assert discovered_height() == "optional"
        marker = registry / "robot_retarget_height_modes/lab_solver"
        marker.parent.mkdir()
        marker.write_text("none")
        assert discovered_height() == "none"
        marker.write_text("required")
        assert discovered_height() == "required"
        profile = overlay / "lab_solver.json"
        original = json.loads((configs / "robots/g1/retarget/gmr.json").read_text())
        profile.write_text(json.dumps({**original, "backend": "lab_solver"}))
        result = subprocess.run([*base, "--config", configs / "robots/g1/reference.yaml",
                                 "--initial-mode", "retarget", "--retarget-config", profile, "--check"],
                                env=env, capture_output=True, text=True, timeout=10)
        assert result.returncode and "requires --actual-human-height" in result.stderr, result
        unsafe = Path(directory) / "invalid.yaml"
        replay = yaml.safe_load((configs.parent / "src/motion/planner/examples/g1/replay.yaml").read_text())
        replay["allowed_targets"] = ["robot", "simulator"]
        unsafe.write_text(yaml.safe_dump(replay))
        check([*planner, "--planner-config", unsafe], "restricted to simulation")
        client = yaml.safe_load((configs / "robots/g1/inference/simulator.yaml").read_text())
        if "sim2real_g1_vla_v1" in manifest["vla_backends"]:
            for override, error in [({"allowed_targets": ["robot"]}, "forbids this target"),
                                    ({"robot": "lab_bot"}, "disagrees with robot"),
                                    ({"joint_names": ["hip"]}, "joint order"),
                                    ({"hand_id": "revo2"}, "hand assembly")]:
                unsafe.write_text(yaml.safe_dump({**client, **override}))
                check([*base, "--config", configs / "robots/g1/reference.yaml", "--initial-mode", "vla",
                       "--body-only", "--vla-config", unsafe], error)
        client["protocol"] = "unsupported"
        unsafe.write_text(yaml.safe_dump(client))
        check([*base, "--config", configs / "robots/g1/reference.yaml", "--initial-mode", "vla",
               "--vla-config", unsafe], "Unknown remote policy protocol" if manifest["vla"] else "Disabled Reference adapter")
        malformed = Path(directory) / "bad.json"
        doc = json.loads(clip.read_text())
        doc["frames"][0][0][3:] = [0, 0, 0, 0]
        malformed.write_text(json.dumps(doc))
        check([*body, "--human-file", malformed], "Invalid human pose")
    rclpy.init()
    try:
        exercise(planner, "planner")
        exercise(body, "retarget")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main(*sys.argv[1:])
