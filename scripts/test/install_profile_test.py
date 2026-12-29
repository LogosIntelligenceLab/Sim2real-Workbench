"""Smoke-test a freshly installed profile. Source .env before running this file."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def run(*args, **kwargs):
    subprocess.run(args, check=True, **kwargs)


def ctest(directory):
    run("ctest", "--output-on-failure", "--no-tests=error", cwd=directory)


def binary(package, name):
    return Path("install", package, "lib", package, name).resolve(strict=True)


CORE = {"robot_interfaces", "robot_common", "robot_description"}
HUMAN_INPUT = {"robot_human_input", "robot_interfaces", "robot_common"}
MAPPING = HUMAN_INPUT | {"robot_hand_mapping", "robot_ik_common"}
MOTION = CORE | MAPPING | {"robot_retarget", "robot_planner", "robot_reference"}
PREVIEW = CORE | {"robot_simulator", "robot_hardware", "robot_camera", "robot_workbench"}
SIMULATION = PREVIEW | MOTION | {"robot_wbc", "robot_recorder", "robot_dataset_tools", "unitree_hg"}
PACKAGES = {
    "default": PREVIEW | MOTION,
    "minimal": CORE,
    "human-input": HUMAN_INPUT,
    "planner": {"robot_common", "robot_description", "robot_planner"},
    "retarget": CORE | MAPPING | {"robot_retarget"},
    "reference": MOTION,
    "wbc": CORE | HUMAN_INPUT | {"robot_wbc", "robot_hardware"},
    "recording": CORE | {"unitree_hg", "robot_recorder"},
    "dataset": CORE | {"unitree_hg", "robot_dataset_tools"},
    "camera": {"robot_camera", "robot_hardware"},
    "hand": {"robot_hand", "robot_hardware", "robot_interfaces", "robot_description", "robot_common"},
    "voice": {"robot_voice"},
    "temperature": CORE | {"robot_hardware", "robot_temperature", "robot_voice"},
    "unitree": {"robot_temperature", "robot_interfaces", "robot_voice", "robot_common", "robot_description", "robot_hardware", "robot_unitree"},
    "preview": PREVIEW,
    "platform": PREVIEW | MOTION | {"robot_wbc", "robot_recorder", "robot_hand", "robot_voice", "robot_temperature"},
    "simulation": SIMULATION,
    "full": SIMULATION | {"robot_unitree", "robot_hand", "robot_video_sender", "robot_voice", "robot_temperature"},
}


def cmake_options(package):
    result = {}
    for line in Path("build", package, "CMakeCache.txt").read_text().splitlines():
        if line.startswith(("//", "#")) or "=" not in line:
            continue
        key, value = line.split("=", 1)
        result[key.split(":")[0]] = value
    return result


def check_unitree_install():
    options = cmake_options("robot_unitree")
    directory = Path("install/robot_unitree/lib/robot_unitree")
    models = set(options["SIM2REAL_UNITREE_MODELS"].replace(",", ";").split(";"))
    expected = {model + "_io_sidecar" for model in models}
    assert {p.name for p in directory.glob("*_io_sidecar")} == expected, expected
    for name in expected | {"unitree_release_motion"}:
        assert os.access(directory / name, os.X_OK), name
    # Check actual registry declarations against the installed SDK programs.
    profiles = [json.loads(subprocess.check_output(
        [binary("robot_description", "robot_profile"), "describe", model], text=True)) for model in models]
    expects_voice = any(profile.get("voice_provider") == "robot_unitree/unitree_voice" for profile in profiles)
    marker = directory.parents[1] / "share/ament_index/resource_index/robot_camera_helpers/unitree_videohub"
    helper = directory.parents[1] / marker.read_text().strip()
    assert helper.is_file() and os.access(helper, os.X_OK), helper
    enabled = options["SIM2REAL_UNITREE_TEMPERATURE"].upper() in {"ON", "YES", "TRUE", "1"}
    assert (directory.parent / "librobot_temperature_driver_unitree_hg.so").is_file() == enabled
    assert not (directory / "temperature_node").exists()
    enabled = options["SIM2REAL_UNITREE_VOICE"].upper() in {"ON", "YES", "TRUE", "1"}
    assert os.access(directory / "unitree_voice", os.X_OK) == (enabled and expects_voice)


def check_dependencies(profile, *, onnx, umr):
    expected = PACKAGES[profile]
    if onnx and "robot_retarget" in expected:
        expected = expected | {"robot_smr"}
    installed = {p.name for p in Path("install").iterdir() if p.is_dir() and not p.name.startswith(".")}
    assert expected == installed, (profile, "missing", expected-installed, "unexpected", installed-expected)
    if "robot_smr" in installed:
        index = Path("install/robot_smr/share/ament_index/resource_index")
        assert (index / "robot_retarget_height_modes/smr").read_text().strip() == "none"
        assert (index / "robot_retarget_backends/smr").is_file()
        assert Path("install/robot_smr/lib/librobot_retarget_backend_smr.so").is_file()
        if cmake_options("robot_smr")["BUILD_TESTING"] == "ON":
            ctest("build/robot_smr")
        if "robot_reference" in installed:
            info = json.loads(subprocess.check_output([binary("robot_reference", "reference_node"), "--describe"]))
            assert "smr" in info["retarget"], info
    if "robot_reference" in installed and cmake_options("robot_reference")["BUILD_TESTING"] == "ON":
        run("ctest", "--output-on-failure", "--no-tests=error", "-R",
            "^reference_(planner_worker|source_validation)$", cwd="build/robot_reference")
    if "robot_unitree" in installed:
        check_unitree_install()
    if "robot_interfaces" in installed:
        from robot_interfaces.msg import RobotReference
        assert RobotReference().joint_pos is not None
        if "robot_hand" in installed:
            from robot_interfaces.msg import HandCapabilities, HandControl, HandControlAction, HandTelemetry, HandTactile
            assert HandCapabilities().control_modes == [] and HandControlAction().command == HandControl()
            assert not HandTelemetry().effort_nm and not HandTactile().pressure_pa
    excluded = ["torch"]
    common = Path("install/robot_common")
    if onnx:
        assert importlib.util.find_spec("onnxruntime") is not None
        assert (common / "lib/libonnxruntime.so.1").is_file()
        assert (common / "share/robot_common/cmake/onnxruntime.cmake").is_file()
    else:
        excluded.append("onnxruntime")
        assert not list(common.rglob("libonnxruntime.so*"))
    assert Path("install/robot_retarget/lib/libclarabel_c.so").is_file() == umr
    if "robot_dataset_tools" not in installed:
        excluded += ["av", "pyarrow"]
    if not installed.intersection({"robot_retarget", "robot_simulator"}):
        excluded.append("mjviser")
        if profile == "wbc" and cmake_options("robot_wbc")["BUILD_TESTING"] == "ON":
            assert importlib.util.find_spec("zmq") is not None
        else:
            excluded.append("zmq")
        assert not Path("install/robot_common/include/common/viewer.hpp").exists()
        if profile != "dataset":
            excluded.append("mujoco")
    if not installed.intersection({"robot_recorder", "robot_dataset_tools"}):
        excluded.append("mcap")
    for name in excluded:
        assert importlib.util.find_spec(name) is None, f"Unexpected {name} in {profile}"


def preview():
    run(sys.executable, "src/simulation/simulator/test/live_test.py",
        binary("robot_simulator", "simulator_node"), timeout=75)
    with tempfile.TemporaryDirectory() as tmp:
        run(binary("robot_workbench", "workbench"), "--preset", "preview",
            "--state-dir", tmp, "--preflight", "--json", cwd=tmp)
    run(sys.executable, "src/workbench/test/installed_preview_test.py")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=sorted(PACKAGES))
    parser.add_argument("--with-onnx", action="store_true", help="Expect the optional ONNX backends")
    parser.add_argument("--with-umr", action="store_true", help="Expect the optional native UMR solver")
    args = parser.parse_args()
    profile = args.profile
    packages = PACKAGES[profile]
    if args.with_onnx and not packages.intersection({"robot_retarget", "robot_planner", "robot_wbc"}):
        parser.error("--with-onnx requires a motion or control package")
    if args.with_umr and "robot_retarget" not in packages:
        parser.error("--with-umr requires a retarget package")
    os.chdir(Path(__file__).resolve().parents[2])
    os.environ.pop("CYCLONEDDS_URI", None)
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="214", SIM2REAL_ROBOT_INTERFACE="lo")
    check_dependencies(profile, onnx=args.with_onnx or profile == "default" or "robot_wbc" in packages,
                       umr=args.with_umr or profile == "full")
    if "robot_temperature" in packages:
        run(binary("robot_temperature", "temperature_node"), "--list-drivers")
        if cmake_options("robot_temperature")["BUILD_TESTING"] == "ON":
            ctest("build/robot_temperature")
    if "robot_voice" in packages:
        run(binary("robot_voice", "voice_node"), "--help")
        if cmake_options("robot_voice")["BUILD_TESTING"] == "ON":
            ctest("build/robot_voice")
        if profile == "voice":
            return
    if profile == "minimal":
        ctest("build/robot_description")
        ctest("build/robot_common")
        run(sys.executable, "scripts/test/install_services_test.py")
    elif profile in ("camera", "hand"):
        ctest("build/robot_hardware")
        ctest("build/robot_" + profile)
        node = binary("robot_" + profile, profile + "_node")
        drivers = subprocess.check_output([node, "--list-drivers"], text=True).splitlines()
        if profile == "camera":
            assert {"uvc", "sv1"}.issubset(drivers), drivers
            run(node, "--driver", "uvc", "--check-driver")
        else:
            built = cmake_options("robot_hand")["BUILD_REVO2"].upper() in {"ON", "YES", "TRUE", "1"}
            assert ("revo2" in drivers) == built, drivers
            if built:
                run(node, "--config", "configs/local/g1/hand/hands.yaml", "--instance", "left_hand", "--check-driver")
    elif profile == "unitree":
        ctest("build/robot_hardware")
        ctest("build/robot_unitree")
    elif profile == "human-input":
        ctest("build/robot_human_input")
    elif profile == "planner":
        ctest("build/robot_planner")
        with tempfile.TemporaryDirectory() as tmp:
            run(binary("robot_planner", "planner_check"), cwd=tmp)
    elif profile == "retarget":
        with tempfile.TemporaryDirectory() as tmp:
            run(binary("robot_retarget", "retarget_node"), "--check", cwd=tmp)
    elif profile == "reference":
        run("scripts/reference.sh", "--target", "simulator", "--body-only",
            "--initial-mode", "retarget", "--retarget-config", "configs/robots/g1/retarget/gmr.json", "--check")
        run("scripts/reference.sh", "--target", "simulator", "--body-only",
            "--initial-mode", "planner", "--planner-only", "--planner-config", "src/motion/planner/examples/g1/replay.yaml", "--check")
    elif profile == "wbc":
        output = subprocess.check_output([binary("robot_wbc", "wbc_node"), "--robot-io", "zmq",
                                          "--config", "configs/robots/g1/wbc/mimiclite_v1_1.yaml", "--describe"])
        info = json.loads(output)
        assert info["control_input"] == "robot_reference", info
        assert info["ready"] and info["reference_kind"] == "robot" and info["planner_backends"] == ["*"], info
        ctest("build/robot_wbc")
    elif profile == "dataset":
        ctest("build/robot_dataset_tools")
        run(sys.executable, "scripts/collection/convert.py", "--help")
        run(sys.executable, "-m", "robot_dataset_tools.lerobot_viewer", "--help")
    elif profile == "recording":
        ctest("build/robot_recorder")
        # recorder_platform exercises optional TTS with no vendor SDK.
    elif profile in ("default", "preview", "platform"):
        if profile == "platform":
            result = json.loads(subprocess.check_output([binary("robot_wbc", "wbc_node"), "--describe"]))
            assert not result["unitree_models"]
        preview()
    elif profile in ("simulation", "full"):
        run(sys.executable, "src/motion/reference/test/source_profiles_test.py",
            binary("robot_reference", "reference_node"), Path.cwd(), timeout=75)
        run(sys.executable, "src/control/wbc/test/extension_test.py", "--source",
            "src/control/wbc/examples/demo_tracker", "--node", binary("robot_wbc", "wbc_node"))


if __name__ == "__main__":
    main()
