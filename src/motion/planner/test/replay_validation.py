"""Exercise the Planner's replay checks without opening a ROS connection."""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def main(executable, recording):
    data = Path(recording).read_text().split()
    with tempfile.TemporaryDirectory() as directory:
        config = Path(directory) / "planner.yaml"
        artifact = Path(directory) / "replay.txt"

        env = os.environ.copy()

        def check(tokens, expected_error=None, target="simulator", backend="g1_reference_replay_v1", robot=""):
            robot_field = f"robot: {robot}\n" if robot else ""
            config.write_text(
                f"schema_version: 1\nbackend: {backend}\n{robot_field}"
                f"rate_hz: 50\ntransport: legacy_stream\nartifact: {artifact.name}\n"
                f"allowed_targets: [{target}]\n"
            )
            artifact.write_text(" ".join(tokens))
            result = subprocess.run([executable, config], env=env, capture_output=True, text=True, timeout=5)
            if expected_error is None:
                assert result.returncode == 0, result.stderr
            else:
                assert result.returncode != 0 and expected_error in result.stderr, result.stderr

        check(data)
        check(data, "restricted to simulation", target="robot")
        check(data[:1] + ["60"] + data[2:], "Invalid replay header")
        check(data[:3] + [data[4], data[3]] + data[5:], "Replay joint order mismatch")
        check(data[:-1], "Invalid replay sample")
        check(data[:-1] + ["nan"], "Invalid replay sample")
        check(data[:-4] + ["0"] * 4, "Invalid replay quaternion")
        check(data + ["0"], "Trailing replay data")

        # A new robot with more than 64 joints requires neither a new
        # reader nor a G1-shaped model. Validate both ID and joint order.
        prefix = Path(directory) / "overlay"
        env["AMENT_PREFIX_PATH"] = str(prefix)
        marker = prefix / "share/ament_index/resource_index/robot_bodies/lab_arm"
        marker.parent.mkdir(parents=True)
        marker.write_text("lab_description")
        model = prefix / "share/lab_description/robot.json"
        model.parent.mkdir()
        names = [f"joint_{i}" for i in range(130)]
        model.write_text(json.dumps(dict(schema_version=1, robot="lab_arm", vendor="lab", root_body="base",
                                         asset="lab_arm_v1", joints=names)))
        check(data, "robot layout disagree", robot="lab_arm")
        replay = "reference_replay_v1"
        sample = ["0"] * len(names) + ["0", "0", "0.5", "1", "0", "0", "0"]
        data = [replay, "lab_arm", "50", "2", *names, *sample, *sample]
        check(data, backend=replay, robot="lab_arm")
        check(data, "requires a robot ID", backend=replay)
        check(data, "restricted to simulation", "robot", replay, "lab_arm")
        check([replay, "other_arm", *data[2:]], "Invalid replay header", backend=replay, robot="lab_arm")
        data[4], data[5] = data[5], data[4]
        check(data, "joint order mismatch", backend=replay, robot="lab_arm")
        check(data, "Invalid backend identifier", backend="../bad", robot="lab_arm")
        bad = prefix / "share/ament_index/resource_index/robot_planner_backends/stale"
        bad.parent.mkdir(parents=True)
        bad.write_text("0")
        check(data, "Unsupported backend ABI", backend="stale", robot="lab_arm")
        bad.write_text("1")
        check(data, "Cannot load", backend="stale", robot="lab_arm")


if __name__ == "__main__":
    main(*sys.argv[1:])
