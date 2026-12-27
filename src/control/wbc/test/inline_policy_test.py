"""Test an independently built tracking adapter with demo_bot's in-memory RobotIO."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from ament_index_python.packages import get_package_prefix
import yaml

from driver_integration_test import main as check_loopback
from extension_test import run_node


def build(work):
    wbc = Path(__file__).resolve().parents[1]
    (work / "CMakeLists.txt").write_text(f"""cmake_minimum_required(VERSION 3.16)
project(loopback_tracker LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(robot_wbc REQUIRED)
add_library(loopback_tracker MODULE "{wbc}/test/fixtures/inline_policy.cpp")
add_library(demo_tracker MODULE "{wbc}/examples/demo_tracker/demo_tracker.cpp")
foreach(backend loopback_tracker demo_tracker)
  target_compile_features(${{backend}} PRIVATE cxx_std_17)
  target_link_libraries(${{backend}} PRIVATE robot_wbc::wbc_core)
endforeach()
install(TARGETS loopback_tracker demo_tracker LIBRARY DESTINATION lib)
""")
    paths = os.environ["AMENT_PREFIX_PATH"] + os.pathsep + os.environ.get("CMAKE_PREFIX_PATH", "")
    subprocess.run(["cmake", "-S", work, "-B", work / "build", f"-DCMAKE_INSTALL_PREFIX={work}",
                    f"-DPython3_EXECUTABLE={sys.executable}"], env=dict(os.environ, CMAKE_PREFIX_PATH=paths),
                   check=True)
    subprocess.run(["cmake", "--build", work / "build", "--target", "install"], check=True)
    os.environ["AMENT_PREFIX_PATH"] = str(work) + os.pathsep + os.environ["AMENT_PREFIX_PATH"]


def exercise(work):
    build(work)
    node = Path(get_package_prefix("robot_wbc")) / "lib/robot_wbc/wbc_node"
    demo = Path(get_package_prefix("demo_bot")) / "share/demo_bot/wbc.yaml"
    cfg = yaml.safe_load(demo.read_text())
    policy = cfg["policies"]["tracker"]
    policy.update(backend="loopback_tracker", policy_config="policy.yaml", require_live_reference=False)
    path = work / "wbc.yaml"
    args = ["--config", path, "--motion-ros-asset", "demo_bot_2dof", "--robot-interface", "lo",
            "--operator-source", "web"]
    marker = work / "share/ament_index/resource_index/robot_wbc_policy/loopback_tracker"
    marker.parent.mkdir(parents=True)
    layout = dict(robot="demo_bot", asset="demo_bot_2dof", joint_names=["hip_joint", "knee_joint"])

    def declare(**changes):
        marker.write_text(json.dumps(dict(abi_version=2, hardware=[dict(layout, **changes)])))

    def params(**changes):
        file = work / "policy.yaml"
        file.write_text(yaml.safe_dump({"loopback": True, **changes}))
        digest = hashlib.sha256(file.read_bytes()).hexdigest()
        (work / "SHA256SUMS").write_text(f"{digest}  policy.yaml\n")

    def describe(ok=True):
        path.write_text(yaml.safe_dump(cfg))
        return run_node(node, os.environ, *args, "--describe", success=ok)

    def check(reason="", io="inline", probe="--check"):
        path.write_text(yaml.safe_dump(cfg))
        report = run_node(node, os.environ, *args, probe, "--json", "--robot-io", io, success=not reason)
        if reason:
            assert reason in report["issues"][0]["detail"], report
        return report

    params()
    declare()
    assert describe()["simulation_only"]
    check("does not allow target robot")
    check(io="zmq")
    for targets in ([], ["both"], ["robot", "robot"]):
        policy["allowed_targets"] = targets
        assert describe(False)["issues"][0]["code"] == "invalid_config"
    policy["allowed_targets"] = ["simulator", "robot"]
    # Conflicting YAML keys must never change the target silently.
    path.write_text(yaml.safe_dump(cfg).replace(
        "    allowed_targets:", "    allowed_targets: [robot]\n    allowed_targets:"))
    duplicate = run_node(node, os.environ, *args, "--describe", success=False)
    assert "Duplicate WBC key" in duplicate["issues"][0]["detail"]
    marker.write_text("2")
    check("Hardware declaration")
    check(io="zmq")
    for mismatch in (dict(robot="other"), dict(asset="other"), dict(joint_names=layout["joint_names"][::-1])):
        declare(**mismatch)
        report = describe()
        assert report["simulation_only"]
        backend = next(entry for entry in report["backends"] if entry["id"] == "loopback_tracker")
        assert not backend["hardware_robots"]
        check("Hardware declaration")
    declare()
    # Even a matching forged marker cannot enable the legacy simulation example.
    legacy = marker.with_name("demo_tracker")
    legacy.write_text(marker.read_text())
    policy["backend"] = "demo_tracker"
    check("did not authorize")
    legacy.unlink()
    policy["backend"] = "loopback_tracker"
    cfg["safety"] = dict(enabled=False)
    check("orientation protection")
    del cfg["safety"]
    params(loopback=False)
    check("did not authorize")
    check("did not authorize", probe="--check-live")
    params(bad_gain=True)
    check("Invalid WBC plugin command")
    params(skip_sample=True)
    check("offline step failed")
    params()
    policy["allowed_targets"] = ["robot"]
    report = describe()
    assert not report["simulation_only"] and not report["simulation_supported"]
    backend = next(entry for entry in report["backends"] if entry["id"] == "loopback_tracker")
    assert backend["hardware_robots"] == ["demo_bot"]
    check("does not allow target simulator", io="zmq")
    assert check()["backend"] == "loopback_tracker"
    check_loopback(path)
    if "--workbench" in sys.argv:
        # Exercise the launchers with --check only. The example driver never
        # touches physical devices, even when selecting the hardware target.
        binary = Path(get_package_prefix("robot_workbench")) / "lib/robot_workbench/workbench"

        def preflight(target, hand, expected):
            env = dict(os.environ, SIM2REAL_ROBOT="demo_bot", SIM2REAL_HAND=hand,
                       SIM2REAL_WBC_CONFIG=str(path))
            result = subprocess.run([binary, "--state-dir", work / f"preflight-{target}-{hand}",
                                     "--target", target, "--robot", "demo_bot", "--hand", hand,
                                     "--reference-mode", "retarget", "--preflight", "--json"],
                                    capture_output=True, text=True, env=env, timeout=80)
            report = json.loads(result.stdout)
            assert report["ready"] == expected == (result.returncode == 0), (report, result.stderr)
            assert report["wbc_config"] == path.name and report["target"] == target, report
            assert report["hand_id"] == ("" if hand == "none" else hand), report
            issues = [(issue["code"], Path(issue["path"])) for issue in report["issues"]]
            assert issues == ([] if expected else [("incompatible", path)]), report

        # Change one constraint at a time. A rejected launch must identify the
        # selected WBC profile, regardless of how the UI phrases the error.
        preflight("robot", "none", True)
        preflight("robot", "two_axis", False)
        preflight("simulator", "none", False)
        policy["allowed_targets"].append("simulator")
        path.write_text(yaml.safe_dump(cfg))
        preflight("simulator", "none", True)
        print("Workbench inline policy preflight passed with target and assembly rejection")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="wbc-inline-") as directory:
        exercise(Path(directory))
