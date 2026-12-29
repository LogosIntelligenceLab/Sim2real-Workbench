"""Build a separate ament package against the installed SDK. No ROS graph or robot."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import yaml


def run_node(node, env, *args, success=True):
    result = subprocess.run([node, *args], env=env, capture_output=True, text=True, timeout=60)
    assert len(result.stdout.splitlines()) == 1, (result.stdout, result.stderr)
    report = json.loads(result.stdout)
    assert report["schema_version"] == 1 and report["ready"] is success, report
    assert (result.returncode == 0) == success and bool(report["issues"]) != success, report
    return report


def check_plugin(node, install, root, work):
    env = os.environ.copy()
    # The synthetic body must be independent of the host hardware selection.
    env.pop("SIM2REAL_ROBOT", None)
    env["AMENT_PREFIX_PATH"] = f"{install}:{env.get('AMENT_PREFIX_PATH', '')}"
    # A plugin using a reserved ID must not replace even a disabled built-in.
    reserved = install / "share/ament_index/resource_index/robot_wbc_policy/sonic"
    reserved.write_text("2")
    reserved.with_name("old_tracker").write_text("1")
    (install / "lib/libold_tracker.so").symlink_to("libdemo_tracker.so")
    body = install / "share/ament_index/resource_index/robot_bodies/wide"
    body.parent.mkdir(parents=True)
    body.write_text("wide")
    package = install / "share/wide"
    package.mkdir()
    (package / "robot.json").write_text(json.dumps(dict(schema_version=1, robot="wide",
            vendor="test", asset="wide_body", root_body="base", joints=[f"axis_{i}" for i in range(256)])))
    (install / "lib/libsonic.so").symlink_to("libdemo_tracker.so")
    catalog = run_node(node, env, "--describe")["backends"]
    assert all(info['planner_backends'] == []
               for info in catalog if info['id'] == 'sonic')
    demo = next(entry for entry in catalog if entry["id"] == "demo_tracker")
    assert demo["simulation_only"] and demo["role"] == "tracking" and {"wide", "g1"} <= set(demo["robots"])
    assert "old_tracker" not in {entry["id"] for entry in catalog}

    # This installation has no matching Unitree body, velocity model or hardware.
    wide = yaml.safe_load((root / "src/control/wbc/test/fixtures/tracking.yaml").read_text())
    wide["robot"] = "wide"
    tracker = wide["policies"].pop("mimiclite")
    tracker.update(backend="demo_tracker", policy_config=str(install / "share/demo_tracker/policy.yaml"))
    wide["policies"]["follow"] = tracker
    wide["flow"]["reference_policy"] = "follow"
    states = wide["flow"]["states"]
    states["follow"] = states.pop("mimiclite")
    states["follow"]["policy"] = "follow"
    targets = states["fixstand"]["transitions"]
    targets["follow"] = targets.pop("mimiclite")
    path = work / "wide.yaml"
    path.write_text(yaml.safe_dump(wide))
    checked = run_node(node, env, "--check", "--json", "--config", path)
    assert checked["robot"] == "wide" and checked["simulation_only"] and checked["backend"] == "demo_tracker"
    blocked = run_node(node, env, "--check", "--json", "--config", path, "--robot-io", "inline", success=False)
    assert blocked["issues"][0]["code"] == "incompatible", blocked

    # Keep the real safety and transition graph. Change all three independent IDs.
    cfg = yaml.safe_load((root / "configs/robots/g1/wbc/mimiclite_v1_1.yaml").read_text())
    velocity = root / "checkpoints/velocity/policy.yaml"
    cfg["policies"] = {
        "walk_model": {"backend": "velocity", "role": "velocity", "policy_config": str(velocity)},
        "research_v1": {
            "backend": "demo_tracker",
            "role": "tracking",
            "motion_backend": "ros",
            "policy_config": str(install / "share/demo_tracker/policy.yaml"),
        },
    }
    flow = cfg["flow"]
    flow["reference_policy"] = "research_v1"
    states = flow["states"]
    states["follow"] = states.pop("mimiclite")
    states["follow"]["policy"] = "research_v1"
    states["velocity"]["policy"] = "walk_model"
    targets = states["velocity"]["transitions"]
    targets["follow"] = targets.pop("mimiclite")
    path = work / "example.yaml"
    path.write_text(yaml.safe_dump(cfg))
    description = run_node(node, env, "--describe", "--config", path)
    assert description["planner_backends"] == ["*"] and description["reference_kind"] == "robot"
    assert description["motion_override"] is False
    assert description["reference_state"] == "follow" and description["simulation_only"]
    assert description["states"]["velocity"]["policy"] == "walk_model"
    assert description["states"]["follow"] == {
        "role": "tracking", "backend": "demo_tracker", "policy": "research_v1"
    }

    args = ("--check", "--json", "--input-source", "file", "--operator-source", "web", "--config", path)
    blocked = run_node(node, env, *args, "--robot-io", "inline", success=False)
    assert blocked["issues"][0]["code"] == "incompatible", blocked
    if velocity.is_file() and velocity.with_suffix(".onnx").is_file():
        run_node(node, env, *args)
        (install / "share/demo_tracker/policy.yaml").write_text("delay_ms: 11\n")
        issue = run_node(node, env, *args, success=False)["issues"][0]
        assert "checksum mismatch" in issue["detail"], issue
    else:
        issue = run_node(node, env, *args, success=False)["issues"][0]
        assert issue["code"] == "missing_model", issue

    for key, value in [("role", "velocity"), ("backend", "unknown_policy")]:
        cfg["policies"]["research_v1"][key] = value
        path.write_text(yaml.safe_dump(cfg))
        bad = run_node(node, env, "--describe", "--config", path, success=False)
        assert bad["issues"][0]["code"] == "invalid_config"
        cfg["policies"]["research_v1"]["role"] = "tracking"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--node", type=Path, required=True)
    parser.add_argument("--source", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[4]
    with tempfile.TemporaryDirectory(prefix="wbc-extension-") as directory:
        work = Path(directory)
        build, install = work / "build", work / "install"
        subprocess.run(["cmake", "-S", args.source, "-B", build,
                        f"-DPython3_EXECUTABLE={sys.executable}",
                        f"-DCMAKE_INSTALL_PREFIX={install}"], check=True)
        subprocess.run(["cmake", "--build", build, "--target", "install"], check=True)
        subprocess.run(["ctest", "--output-on-failure"], cwd=build, check=True)
        check_plugin(args.node, install, root, work)


if __name__ == "__main__":
    main()
