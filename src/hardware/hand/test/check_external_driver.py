"""Build a separate two-axis driver against the installed public API and exercise it via ROS."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.msg import (HandAction, HandCommand, HandInfo, HandState, HandCapabilities,
                                  HandTelemetry, HandTactile, HandControl, HandControlAction)
from rclpy.qos import qos_profile_sensor_data

CONFIG = """\
robot: demo
namespace: /test
name: gripper
driver: two_axis
driver_config: {label: bench}
rate_hz: 100
command_timeout_s: 0.3
"""


def register_assembly(overlay):
    package = overlay/"share"/"hand_test"
    (package/"hands").mkdir(parents=True)
    profile = dict(schema_version=1, robot="bench_arm", asset="bench_body", vendor="test",
                   root_body="base", joints=["elbow"])
    (package/"robot.json").write_text(json.dumps(profile))
    markers = overlay/"share"/"ament_index"/"resource_index"
    (markers/"robot_bodies").mkdir(exist_ok=True)
    (markers/"robot_bodies"/"bench_arm").write_text("hand_test")
    (markers/"robot_hand_assemblies").mkdir(exist_ok=True)
    for name in ("pinch", "swapped", "unbound"):
        left = dict(joints=["bend", "spread"], lower=[0., -.4], upper=[1., .4], rest=[0., 0.])
        if name == "swapped":
            left["joints"].reverse()
        assembly = dict(schema_version=1, robot="bench_arm", body_asset="bench_body", id=name,
                        asset=f"bench_body_{name}", left=left)
        if name != "unbound":
            assembly["driver"] = "two_axis"
        (package/"hands"/f"bench_arm_{name}.json").write_text(json.dumps(assembly))
        (markers/"robot_hand_assemblies"/f"bench_arm_{name}").write_text("hand_test")


def check_bridge(node_binary, config, environment, *, assembled=False, mode="position", instance=None):
    rclpy.init()
    node = rclpy.create_node("external_hand_driver_test")
    prefix = "/test/hand/left/" if assembled else "/test/hand/gripper/"
    info, states, actions = [], [], []
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(HandInfo, prefix+"info", info.append, retained)
    node.create_subscription(HandState, prefix+"state", states.append, 8)
    node.create_subscription(HandAction, prefix+"action", actions.append, 8)
    capabilities, telemetry, tactile, controls = [], [], [], []
    node.create_subscription(HandCapabilities, prefix+"capabilities", capabilities.append, retained)
    node.create_subscription(HandTelemetry, prefix+"telemetry", telemetry.append, qos_profile_sensor_data)
    node.create_subscription(HandTactile, prefix+"tactile", tactile.append, qos_profile_sensor_data)
    node.create_subscription(HandControlAction, prefix+"control_action", controls.append, 8)
    commands = node.create_publisher(HandCommand, prefix+"command", 1)
    advanced = node.create_publisher(HandControl, prefix+"control", 1)

    def wait(condition):
        deadline = time.monotonic() + 7
        while not condition() and time.monotonic() < deadline:
            assert process.poll() is None
            rclpy.spin_once(node, timeout_sec=.05)
        assert condition(), (len(info), len(states), len(actions))

    args = ["--instance", instance] if instance else []
    process = subprocess.Popen([node_binary, "--config", config, *args], env=environment)
    try:
        active = commands if mode == "position" else advanced
        wait(lambda: info and states and capabilities and tactile and telemetry and active.get_subscription_count() == 1)
        assert (advanced if active is commands else commands).get_subscription_count() == 0
        caps = capabilities[-1]
        assert caps.driver == "two_axis" and caps.robot == states[-1].robot
        assert caps.hand_id == ("pinch" if assembled else "") and caps.side == ("left" if assembled else "")
        assert caps.active_mode == mode and not caps.read_only and caps.tactile_published
        assert set(caps.control_modes) == {"position", "velocity", "effort", "impedance"}
        assert caps.stream_id == telemetry[-1].stream_id == tactile[-1].stream_id == states[-1].stream_id
        assert list(telemetry[-1].effort_nm) == [.125, -.25] and list(telemetry[-1].temperature_c) == [31.]
        assert list(tactile[-1].pressure_pa) == [120., 130.] and tactile[-1].header.frame_id == "pad_frame"
        def stamps(items):
            return {(m.sequence, m.header.stamp.sec, m.header.stamp.nanosec) for m in items}
        wait(lambda: stamps(states) & stamps(tactile) & stamps(telemetry))
        assert not actions
        assert info[-1].serial_number == "bench"
        assert not info[-1].sdk_version and info[-1].baudrate == 0
        assert info[-1].joint_names == ["bend", "spread"]
        state = states[-1]
        if assembled:
            assert list(caps.position_max_rad)[0] == .75
            assert state.name == "left_hand" and state.robot == "bench_arm"
        else:
            assert state.name == "gripper" and state.robot == "demo"
        assert state.joint_names == info[-1].joint_names
        assert not state.motor_feedback_valid and not state.position_raw
        assert list(state.joint_pos) == [.25, -.125]
        if mode != "position":
            command = HandControl()
            command.joint_names = state.joint_names
            command.mode = mode
            command.stream_id = caps.stream_id
            if mode == "velocity":
                command.joint_vel = [.5, -.5]
            elif mode == "effort":
                command.effort_nm = [.125, -.25]
            else:
                command.joint_pos = [.25, -.125]
                command.stiffness_nm_rad = [1., 1.]
                command.damping_nm_s_rad = [.25, .25]
            command.header.stamp = node.get_clock().now().to_msg()
            advanced.publish(command)
            wait(lambda: controls and controls[-1].reason == "timeout_stop")
            assert controls[0].reason == "target" and controls[0].command == command
            assert not actions and not controls[-1].command.joint_vel and not controls[-1].command.effort_nm
        else:
            command = HandCommand()
            command.header.stamp = node.get_clock().now().to_msg()
            command.joint_names = state.joint_names
            command.joint_pos = [.5, -.25]
            commands.publish(command)
            wait(lambda: actions and actions[-1].reason == "timeout_hold")
            assert actions[0].reason == "target" and list(actions[0].joint_pos) == [.5, -.25]
            assert not actions[0].position_raw
            assert list(actions[-1].joint_pos) == [.25, -.125]
            assert len(actions) <= 9  # At most eight target writes at 25 Hz, then a hold.
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_node()
        rclpy.shutdown()
    assert process.returncode == 0


def main():
    prefix, cmake, node_binary = sys.argv[1:]
    os.environ.pop("CYCLONEDDS_URI", None)
    os.environ.update(ROS_DOMAIN_ID=str(185 + os.getpid() % 20), ROS_LOCALHOST_ONLY="1")
    with tempfile.TemporaryDirectory(prefix="external-hand-") as tmp:
        root = Path(tmp)
        source = Path(__file__).resolve().parents[1]/"examples"/"two_axis"
        build, overlay = root/"build", root/"install"
        subprocess.run([cmake, "-S", source, "-B", build, f"-DCMAKE_INSTALL_PREFIX={overlay}",
                        f"-Drobot_hand_DIR={prefix}/share/robot_hand/cmake",
                        f"-DPython3_EXECUTABLE={sys.executable}"], check=True)
        subprocess.run([cmake, "--build", build, "--target", "install"], check=True)
        # The driver is discovered from the independent overlay.
        environment = dict(os.environ, XDG_RUNTIME_DIR=tmp,
                           AMENT_PREFIX_PATH=f"{overlay}:{os.environ['AMENT_PREFIX_PATH']}")
        environment.pop("SIM2REAL_HAND_INSTANCE", None)
        drivers = subprocess.check_output([node_binary, "--list-drivers"], text=True, env=environment)
        assert "two_axis" in drivers.splitlines()
        config = root/"hand.yaml"
        check = [node_binary, "--config", config, "--check-driver"]
        for invalid in [CONFIG.replace("gripper", "bad/instance"), CONFIG.replace("gripper", "left"),
                        CONFIG.replace("gripper", "right"), CONFIG.replace("two_axis", "../two_axis"), CONFIG.replace("label", "unknown"),
                        CONFIG.replace("driver: two_axis", "driver: missing_hand_driver")]:
            config.write_text(invalid)
            result = subprocess.run(check, env=environment, timeout=5)
            assert result.returncode == 1
        config.write_text(CONFIG)
        environment["SIM2REAL_HAND_INSTANCE"] = "wrong_device"
        mismatch = subprocess.run(check, env=environment, timeout=5, capture_output=True, text=True)
        assert mismatch.returncode == 1 and "service instance" in mismatch.stderr
        environment["SIM2REAL_HAND_INSTANCE"] = "gripper"
        subprocess.run(check, env=environment, timeout=5, check=True)
        check_bridge(node_binary, config, environment)

        # An assembly ID is independent from the installed driver ID.
        register_assembly(overlay)
        environment.pop("SIM2REAL_HAND_INSTANCE")
        attached = CONFIG.replace("demo", "bench_arm").replace("gripper", "left_hand")
        config.write_text(attached)
        subprocess.run([*check, "--hand", "pinch"], env=environment, timeout=5, check=True)
        for content, name, reason in [
            (attached, "missing", "Unknown hand assembly"),
            (attached, "none", "no hand"),
            (attached, "unbound", "driver does not match"),
            (attached, "swapped", "joint names or order"),
            (attached.replace("left_hand", "right_hand"), "pinch", "no right_hand"),
            (attached.replace("left_hand", "gripper"), "pinch", "requires name"),
            (attached.replace("two_axis", "wrong_driver"), "pinch", "driver does not match"),
            (attached + "hand_id: pinch\n", "swapped", "conflicting hand_id"),
        ]:
            config.write_text(content)
            result = subprocess.run([*check, "--hand", name], env=environment, timeout=5,
                                    capture_output=True, text=True)
            assert result.returncode == 1 and reason in result.stderr, result
        limits = attached + "hand_id: pinch\nposition_limits_rad: "
        for invalid in ("{bend: [0, 1.1]}", "{bend: [.2, .8]}", "{spread: [0, .nan]}",
                        "{unknown: [0, .75]}", "{bend: [0, 0]}"):
            config.write_text(limits + invalid)
            assert subprocess.run(check, env=environment, timeout=5).returncode == 1
        config.write_text(limits + "{bend: [0, .75]}")
        subprocess.run(check, env=environment, timeout=5, check=True)
        check_bridge(node_binary, config, environment, assembled=True)
        for mode in ("velocity", "effort", "impedance"):
            config.write_text(CONFIG + f"control_mode: {mode}\n")
            check_bridge(node_binary, config, environment, mode=mode)
        (root/"settings.yaml").write_text("label: bench\n")
        named = CONFIG.replace("name: gripper\n", "").replace("{label: bench}", "settings.yaml")
        config.write_text("gripper:\n" + "".join("  " + line for line in named.splitlines(keepends=True)))
        check_bridge(node_binary, config, environment, instance="gripper")
        bound = dict(environment, SIM2REAL_HAND_INSTANCE="gripper", SIM2REAL_ROBOT="wrong")
        refused = subprocess.run([*check, "--instance", "gripper"], env=bound,
                                 capture_output=True, text=True, timeout=5)
        assert refused.returncode and "does not match the service robot" in refused.stderr
        for args in (["--instance", "missing"], []):
            assert subprocess.run([*check, *args], env=environment, timeout=5).returncode == 1
        for patch in ("control_mode: unknown", "side: right", "driver_config: {}"):
            config.write_text(attached + patch + "\n")
            assert subprocess.run(check, env=environment, timeout=5).returncode == 1
        (overlay/"share/ament_index/resource_index/robot_hand_drivers/two_axis").write_text("1")
        config.write_text(CONFIG)
        old = subprocess.run(check, env=environment, timeout=5, capture_output=True, text=True)
        assert old.returncode == 1 and "Unsupported driver ABI" in old.stderr


if __name__ == "__main__":
    main()
