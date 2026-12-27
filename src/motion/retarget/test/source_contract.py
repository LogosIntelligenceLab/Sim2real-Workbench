"""Exercise the shared source preflight without ROS publishers."""

from copy import deepcopy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def check_hand_selection(node, directory):
    # A right-only hand on a known body needs neither a custom body solver nor a hand MJCF.
    share = Path(directory) / "share"
    package = share / "pinch_test"
    registry = share / "ament_index/resource_index/robot_hand_assemblies"
    registry.mkdir(parents=True)
    (registry / "g1_pinch").write_text("pinch_test")
    (package / "hands").mkdir(parents=True)
    joints = ["pinch", "twist"]
    side = dict(joints=joints, lower=[0, -.4], upper=[1, .4], rest=[0, 0])
    description = dict(schema_version=1, robot="g1", body_asset="g1_29dof",
                       id="pinch", asset="g1_pinch", right=side)
    registration = package / "hands/g1_pinch.json"
    env = dict(os.environ, AMENT_PREFIX_PATH=directory + os.pathsep + os.environ["AMENT_PREFIX_PATH"])

    def run(hand="pinch", error=None, *extra):
        result = subprocess.run([node, "--robot", "g1", "--check", "--no-viewer", "--hand", hand, *extra],
                                env=env, capture_output=True, text=True, timeout=10)
        if error is None:
            assert result.returncode == 0, result.stderr
        else:
            assert result.returncode != 0 and error in result.stderr, result.stderr

    registration.write_text(json.dumps(description))
    run("none")
    run("none", "Conflicting", "--retarget-hands")
    run("revo2")
    run(error="Provide a hand mapping")
    description["hand_mapping"] = "grip.json"
    registration.write_text(json.dumps(description))
    angles = dict(joints=joints, open=[0, 0], closed=[1, -.4])
    profile = dict(schema_version=1, hand_id="pinch", backend="trigger", right=angles)
    for changes, error in [
        ({}, None),
        (dict(hand_id="revo2"), "assembly"),
        (dict(backend="missing_mapper"), "missing_mapper"),
        (dict(left=angles), "side"),
        (dict(right=dict(angles, joints=joints[::-1])), "order"),
        (dict(right=dict(angles, closed=[.2])), "count"),
        (dict(right=dict(angles, closed=[.2, -.6])), "limits"),
    ]:
        (package / "grip.json").write_text(json.dumps({**profile, **changes}))
        run(error=error)


def main(node, source):
    original = json.loads(Path(source).read_text())
    mapping = Path(__file__).resolve().parents[3] / "core/description/profiles/mappings/revo2_ik.json"
    original["hands"] = json.loads(mapping.read_text())["hands"]
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "profile.json"

        def check(config, error=None, hands=True):
            path.write_text(json.dumps(config))
            args = [node, "--check", "--config", path, "--input-source", "body"]
            if hands:
                args.append("--retarget-hands")
            result = subprocess.run(args, capture_output=True, text=True, timeout=10)
            if error is None:
                assert result.returncode == 0, result.stderr
            else:
                assert result.returncode != 0 and error in result.stderr, result.stderr

        check(original)
        check(dict(original, hand_id="other"), "Hand mapping does not match the selected assembly")
        check(dict(original, hands=[]), "pair of Revo2")
        check(dict(original, hands=[]), hands=False)
        check(dict(original, input_source="vr"), "Input source and Retarget config disagree")
        check(dict(original, hands=original["hands"][::-1]), "hand side")
        for n in (5, 7):
            config = deepcopy(original)
            joints = config["hands"][0]["joint_names"]
            config["hands"][0]["joint_names"] = (joints * 2)[:n]
            check(config, "joint order")
        config = deepcopy(original)
        config["hands"][1]["neutral"][0].pop()
        check(config, "calibration columns")
        check_hand_selection(node, tmp)


if __name__ == "__main__":
    main(*sys.argv[1:])
