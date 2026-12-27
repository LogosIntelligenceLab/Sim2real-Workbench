"""Exercise the native C++ WBC against the repository's native simulator."""

import os
os.environ["ROS_DOMAIN_ID"] = "207"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ.pop("CYCLONEDDS_URI", None)

from pathlib import Path
import argparse
import math
import subprocess
import sys
import tempfile
import time
import uuid

import rclpy
from robot_interfaces.msg import (ControlStatus, EndEffectorReference, HandCommand,
                                  HumanBodyReference,
                                  PicoBody, RobotAction, RobotReference, RobotState, VrInput)


ROOT = Path(__file__).resolve().parents[4]
SIM = ROOT / "install/robot_simulator/lib/robot_simulator/simulator_node"
WBC = ROOT / "install/robot_wbc/lib/robot_wbc/wbc_node"
RETARGET = ROOT / "install/robot_retarget/lib/robot_retarget/retarget_node"
RECORDER = ROOT / "install/robot_recorder/lib/robot_recorder/episode_recorder"
CONFIG = ROOT / "configs/robots/g1/wbc/mimiclite_v1_1.yaml"


def main():
    args = argparse.ArgumentParser()
    args.add_argument("--body-only", action="store_true")
    args.add_argument("--with-retarget", action="store_true")
    args.add_argument("--with-recorder", action="store_true")
    args.add_argument("--input-source", choices=("vr", "body", "file"), default="vr",
                      help="Recorder topic selection (default vr). Retarget uses the PICO fixture.")
    args.add_argument("--auto-height", action="store_true")
    args.add_argument("--zero-body-timestamp", action="store_true")
    args.add_argument("--stream-recovery", action="store_true")
    args.add_argument("--wbc-config", type=Path)
    args.add_argument("--reference-dropout", action="store_true")
    args.add_argument("--wbc-binary",type=Path,default=WBC)
    args.add_argument("--sim-binary",type=Path,default=SIM)
    args.add_argument("--retarget-binary",type=Path,default=RETARGET)
    args.add_argument("--robot-motion", type=Path,
                      help="Stream a 50 Hz G1 .robot.motion from sonic_motion.py")
    args.add_argument("--reference-entry-gate",action='store_true')
    args.add_argument("--assert-upright",action='store_true')
    args.add_argument('--sonic-hold-s',type=float,default=.7)
    args.add_argument('--raw-recording',type=Path)
    args.add_argument('--trace-dir',type=Path)
    args.add_argument('--free-root',action='store_true')
    args.add_argument('--reference-entry-yaw',type=float,default=0.,
                      help='Turn a synthetic G1 reference before the Velocity-to-tracking handover')
    options = args.parse_args()
    if options.reference_dropout and options.with_retarget:
        args.error("--reference-dropout uses the synthetic reference publisher")
    if options.reference_entry_gate and options.with_retarget:
        args.error('--reference-entry-gate uses the synthetic reference publisher')
    if (options.auto_height or options.zero_body_timestamp or options.stream_recovery) and not options.with_retarget:
        args.error("Retarget-specific checks require --with-retarget")
    asset = "g1_29dof" if options.body_only else "g1_29dof_revo2"
    config = CONFIG
    if options.wbc_config:
        config = options.wbc_config.resolve()
    import yaml
    deployment = yaml.safe_load(config.read_text())
    robot = deployment['robot']
    flow = deployment["flow"]
    has_velocity = "velocity" in flow["states"]
    policy_id = flow["reference_policy"]
    tracking_state = next(state for state, item in flow["states"].items()
                          if item.get("policy") == policy_id)
    policy = deployment["policies"][policy_id]
    backend = policy.get("backend", policy.get("type"))
    if backend == "tracking":
        backend = "mimiclite"
    if robot != "g1":
        options.body_only = True
        asset = policy["motion_ros_asset"]
    manifest = yaml.safe_load((config.parent / policy["policy_config"]).read_text())
    use_raw = options.with_retarget
    if options.with_recorder and not use_raw:
        args.error("--with-recorder requires PICO input")
    if backend in ("sonic", "anchor"):
        reference_pose = [manifest["joints"][name]["default_pos"] for name in manifest["joint_names"]]
    elif backend in ("mimiclite", "scalebfm", "humaniom", "sparse"):
        from robot_description.motion_contracts import RPD_G1_JOINT_NAMES
        canonical = RPD_G1_JOINT_NAMES if robot == 'g1' else list(manifest['default_joint_pos'])
        defaults = (dict(zip(manifest['joint_names'], manifest['default_pos'])) if backend == 'scalebfm'
                    else manifest['default_joint_pos'])
        reference_pose = [defaults[n] for n in canonical]
    else:
        args.error(f"No synthetic reference fixture for backend {backend}")
    if options.reference_entry_yaw and (options.with_retarget or options.reference_entry_gate):
        args.error('--reference-entry-yaw requires an already streaming synthetic G1 reference')
    raw_recording=None
    if options.raw_recording:
        import json
        raw_recording=json.loads(options.raw_recording.read_text())
        if not raw_recording:args.error('Empty raw recording')
    if options.robot_motion:
        if (robot != "g1" or backend not in ("sonic", "mimiclite", "scalebfm", "humaniom", "sparse")
                or options.with_retarget or options.reference_entry_yaw):
            args.error("--robot-motion needs a G1 joint reference for a supported tracking backend")
        import numpy as np
        from robot_description.motion_contracts import RPD_G1_JOINT_NAMES
        with options.robot_motion.open() as f:
            header = f.readline().split()
            names = f.readline().split()
            frames = np.loadtxt(f, ndmin=2)
        if (not header or header[0] not in ("g1_motion_v1", "supermimic_motion_v1")
                or header[1:] != ["50", str(len(frames))]
                or names != list(RPD_G1_JOINT_NAMES) or len(frames) < 2
                or frames.shape[1] != 71 or not np.isfinite(frames).all()
                or not np.allclose(np.linalg.norm(frames[:, 3:7], axis=1), 1, atol=1e-4)):
            args.error("Invalid G1 motion header, joint order, frame layout or orientation")
        options.sonic_hold_s = max(options.sonic_hold_s, len(frames) / 50 + 1)
    if use_raw:
        import json
        import numpy as np
        fixture = json.loads((ROOT / "src/motion/human_input/test/pico_standing.json").read_text())
        names = fixture["joint_names"]
        standing = np.array(fixture["joint_poses"])
    sim_duration = (15 if options.reference_dropout else 12 if options.stream_recovery else 9)
    sim_duration += math.ceil(max(0, options.sonic_hold_s - .7))
    sim_args = [str(options.sim_binary), "--scene", "empty", "--state-port", "25590",
                            "--command-port", "25591", "--viewer-port", "28080",
                            "--control-port", "25592",
                            "--duration", str(sim_duration)]
    if robot != "g1":sim_args.extend(["--robot",robot])
    if options.body_only:
        sim_args.append("--body-only")
    if options.trace_dir:
        options.trace_dir.mkdir(parents=True, exist_ok=True)
        # Real-time producers must not wait for a shared results filesystem.
        # Keep samples on the host and export them after both processes stop.
        trace_tmp = tempfile.TemporaryDirectory(prefix="wbc-trace-")
        trace_path = Path(trace_tmp.name)
        sim_args.extend(["--trace", str(trace_path / "sim.csv")])
    sim = subprocess.Popen(sim_args, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, text=True)
    retarget = None
    if options.with_retarget:
        retarget_args = [str(options.retarget_binary), "--no-viewer", "--no-voice-prompts"]
        if not options.auto_height:
            retarget_args.extend(("--actual-human-height", "1.8"))
        if not options.body_only:
            retarget_args.append("--retarget-hands")
        retarget = subprocess.Popen(retarget_args, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, text=True)
    wbc_args = [str(options.wbc_binary), "--config", str(config), "--robot-io", "zmq",
                            "--low-state-port", "25590", "--low-cmd-port", "25591",
                            "--motion-ros-asset", asset,
                            "--action-topic", "/sim/robot/action",
                            "--control-status.namespace", "/sim", "--no-voice-prompts"]
    if options.trace_dir and backend=='sonic':
        wbc_args.extend(['--policy-trace',str(trace_path / 'policy')])
    wbc = subprocess.Popen(wbc_args,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node("native_wbc_sim_test")
    vr = node.create_publisher(VrInput, "/pico/controllers", 32)
    reference = None if options.with_retarget else node.create_publisher(
        RobotReference, "/robot/reference", 32)
    raw = node.create_publisher(PicoBody, "/pico/body_raw", 32) if use_raw else None
    sent_raw = []
    received_references = []
    received_humans = []
    if options.with_retarget:
        node.create_subscription(RobotReference, "/robot/reference", received_references.append, 32)
        node.create_subscription(HumanBodyReference, "/robot/body", received_humans.append, 32)
    statuses, actions, hand_commands = [], [], []
    simulator_states = []
    node.create_subscription(RobotState, "/sim/robot/state", simulator_states.append, 32)
    node.create_subscription(ControlStatus, "/sim/control/status", statuses.append, 32)
    node.create_subscription(RobotAction, "/sim/robot/action", actions.append, 32)
    node.create_subscription(HandCommand, "/sim/hand/left/command", hand_commands.append, 32)
    vr_stream, ref_stream = str(uuid.uuid4()), str(uuid.uuid4())
    body_stream = vr_stream
    sequence = 0
    reference_yaw = 0.
    motion_start = [None]
    publish_reference = not options.reference_entry_gate
    recording_temp = None
    recorder = None
    try:
        def tick(buttons=""):
            nonlocal sequence
            started = time.monotonic()
            now = time.monotonic_ns()
            frame = VrInput()
            frame.stream_id, frame.sequence = vr_stream, sequence
            frame.sample_timestamp_ns = now
            stamp=time.time_ns()
            frame.header.stamp.sec,frame.header.stamp.nanosec=divmod(stamp,10**9)
            frame.read_timestamp_ns=now
            frame.left_valid=frame.right_valid=True
            frame.left_trigger=frame.right_trigger=.7
            for button in buttons.split("+"):
                if button:
                    setattr(frame, button, True)
            vr.publish(frame)
            if use_raw and publish_reference:
                sample = PicoBody()
                stamp = time.time_ns()
                sample.header.stamp.sec, sample.header.stamp.nanosec = divmod(stamp, 10**9)
                sample.header.frame_id = "pico_sdk_unity"
                sample.stream_id, sample.sequence = body_stream, sequence
                sample.sample_timestamp_ns = now
                sample.body_timestamp_ns = 0 if options.zero_body_timestamp else now
                sample.joint_names = names
                if raw_recording:
                    sample.joint_poses = raw_recording[min(sequence, len(raw_recording)-1)]['raw']
                else:
                    pose = standing.copy()
                    lift = .04 * math.sin(sequence * .07)
                    for joint, scale in ((16, 1/3), (18, 2/3), (20, 1), (22, 1)):
                        pose[joint, 1] += lift * scale
                    sample.joint_poses = pose.flatten().tolist()
                raw.publish(sample)
                if options.trace_dir:
                    sent_raw.append(sample)
            elif reference is not None and publish_reference:
                motion = RobotReference()
                motion.stream_id, motion.sequence = ref_stream, sequence
                motion.sample_timestamp_ns, motion.schema_version = now, 2
                motion.asset = asset
                if options.robot_motion:
                    elapsed = now - motion_start[0] if motion_start[0] else 0
                    row = frames[min(round(elapsed / 20_000_000), len(frames) - 1)]
                    motion.root_pos_w = row[:3].tolist()
                    motion.root_quat_wxyz = row[3:7].tolist()
                    motion.joint_pos = row[7:36].tolist()
                else:
                    motion.joint_pos = reference_pose
                    motion.root_pos_w = [0.0, 0.0, 0.793]
                    motion.root_quat_wxyz = [math.cos(reference_yaw/2), 0.0, 0.0, math.sin(reference_yaw/2)]
                for side in (() if options.body_only else ("left", "right")):
                    hand = EndEffectorReference()
                    hand.name = side + "_hand"
                    hand.joint_names = [side + "_" + suffix for suffix in (
                        "thumb_proximal_joint", "thumb_metacarpal_joint",
                        "index_proximal_joint", "middle_proximal_joint",
                        "ring_proximal_joint", "pinky_proximal_joint")]
                    hand.joint_pos = [.6, .7, .2, .2, .2, .2]
                    hand.valid = True
                    hand.sample_timestamp_ns = now
                    motion.hands.append(hand)
                if options.trace_dir:
                    received_references.append(motion)
                reference.publish(motion)
            # Drain every subscribed topic each tick; one spin_once handles only
            # one callback and can starve the transition status behind actions.
            while time.monotonic() - started < .016:
                rclpy.spin_once(node, timeout_sec=.001)
            time.sleep(max(0.0, 0.02 - (time.monotonic() - started)))
            sequence += 1
            if sim.poll() is not None or wbc.poll() is not None or retarget and retarget.poll() is not None:
                raise RuntimeError("native simulator, Retarget, or WBC exited")

        def hold(buttons, ticks):
            for _ in range(ticks):
                tick(buttons)

        # Full press/release sessions, matching the PICO button contract.
        hold("", 110)
        # Viewer asset loading may outlast DDS discovery. Do not consume the
        # FixStand request before the simulator has produced its first state.
        ready_deadline = time.monotonic() + 45
        while not simulator_states and time.monotonic() < ready_deadline:
            tick()
        assert simulator_states, "Simulator never published a physical state"
        hold("", 20)
        assert vr.get_subscription_count() > 0
        assert (raw if use_raw else reference).get_subscription_count() > 0
        if options.with_retarget:
            assert received_references, "Retarget did not publish a reference after startup"
        if options.stream_recovery:
            body_stream = str(uuid.uuid4())
            hold("", 45)
            assert any(message.source_stream_id == body_stream for message in received_humans), (
                "Retarget did not accept the transient stream")
            body_stream = vr_stream
            hold("", 80)
            assert received_humans[-1].source_stream_id == vr_stream, (
                "Retarget did not recover its original PICO source")
        if options.with_recorder:
            recording_temp = tempfile.TemporaryDirectory(prefix="native-g1-flow-")
            recording_root = Path(recording_temp.name)
            profile = yaml.safe_load(subprocess.check_output([
                RECORDER, "--config", ROOT / "configs/robots/g1/recorder.yaml",
                "--target", "simulator", "--print-profile", "--input-source", options.input_source,
                *(["--body-only"] if options.body_only else [])]))
            expected_topics = {
                name: spec for name, spec in profile["topics"].items()
                if spec.get("input_source", options.input_source) == options.input_source
                and not (options.body_only and spec.get("requires_hands"))
            }
            profile["ros_domain_id"] = 207
            profile_path = recording_root / "profile.yaml"
            profile_path.write_text(yaml.safe_dump(profile, sort_keys=False))
            recorder = subprocess.Popen([str(RECORDER), "--config", str(profile_path),
                                         "--input-source", options.input_source,
                                         "--output", str(recording_root / "capture"),
                                         "--num-episodes", "1", *(["--body-only"] if options.body_only else [])], stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            assert recorder.stdin is not None
            recorder.stdin.write("start\n")
            recorder.stdin.flush()
        hold("x+y", 5)
        hold("", 115)
        hold("b+y" if has_velocity else "x+y", 5)
        if options.free_root:
            if has_velocity:
                for _ in range(25):
                    if statuses and statuses[-1].fsm_state == "velocity":
                        break
                    tick()
                assert statuses and statuses[-1].fsm_state == "velocity", "Velocity must be active before removing support"
            import json
            from urllib.request import Request,urlopen
            with urlopen(Request('http://127.0.0.1:25592/elastic?enabled=0&length=0.6',data=b'',method='POST'),timeout=5) as response:
                assert not json.load(response)['enabled']
        # Allow new references to arrive after the synchronous support request.
        hold("", 30)
        if options.reference_entry_gate:
            hold('a+b',5)
            hold('',60)
            assert statuses[-1].fsm_state==('velocity' if has_velocity else 'fixstand'),'Entered reference policy with no input'
            assert not statuses[-1].policy_paused,'Velocity balancing was paused'
            assert simulator_states[-1].projected_gravity_b[2]<-.8,'Lost upright balance while input was absent'
            publish_reference=True
            hold('',25)
        if options.robot_motion:
            motion_start[0] = time.monotonic_ns()
        if options.reference_entry_yaw:
            reference_yaw=options.reference_entry_yaw
            hold('',25)
        entry_orientation=simulator_states[-1].root_quat_wxyz
        physical_entry=len(simulator_states)
        hold("a+b", 5)
        hold("", max(1,round(options.sonic_hold_s*50)))
        if options.assert_upright:
            active_states=simulator_states[physical_entry:]
            assert active_states, "No simulator states received during the policy handover"
            for state in active_states:
                gz = state.projected_gravity_b[2]
                assert gz < -.8, (f"Upright check failed at sim t={state.sim_time_ns / 1e9:.3f}s, "
                                  f"gravity_z={gz:.4f}, elastic={not options.free_root}")
        if options.reference_entry_yaw:
            def yaw(q):
                w,x,y,z=q
                return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            entry_yaw=yaw(entry_orientation)
            errors=[abs(math.atan2(math.sin(yaw(s.root_quat_wxyz)-entry_yaw),
                                 math.cos(yaw(s.root_quat_wxyz)-entry_yaw)))
                    for s in simulator_states[physical_entry:]]
            assert errors and max(errors)<.3, ('Stationary reference caused a heading jump',max(errors))
        if options.reference_dropout:
            assert statuses[-1].fsm_state == tracking_state and not statuses[-1].policy_paused, [
                (s.control_step,s.fsm_state,s.policy_paused) for s in statuses[-15:]]
            publish_reference = False
            hold("", 25)
            if backend in ('mimiclite', 'humaniom', 'sparse'):
                assert not statuses[-1].policy_paused, f'{backend} stopped measured-state inference during reference hold'
                assert statuses[-1].fsm_state == tracking_state
            else:
                assert statuses[-1].policy_paused, "Missing reference did not pause the policy"
                assert actions[-1].q_target == actions[-3].q_target, "Paused targets did not hold"
            ref_stream = str(uuid.uuid4())
            publish_reference = True
            hold("", 45)
            assert not statuses[-1].policy_paused, "Fresh reference stream did not resume"
        hold("b+y" if has_velocity else "x+y", 5)
        hold("", 15)
        if recorder:
            recorder.stdin.write("save\n")
            recorder.stdin.flush()
            output, _ = recorder.communicate(timeout=15)
            assert recorder.returncode == 0, output
            session = recording_root / "capture/episodes/episode_000000/session.json"
            import json
            report = json.loads(session.read_text())
            assert report["bag_closed"] and report["phase"] == "saved", report
            metadata = session.parent / "rosbag/metadata.yaml"
            assert metadata.exists()
            bag = yaml.safe_load(metadata.read_text())["rosbag2_bagfile_information"]
            counts = {item["topic_metadata"]["name"]: item["message_count"]
                      for item in bag["topics_with_message_count"]}
            unexpected = counts.keys() - expected_topics.keys()
            assert not unexpected, {"unexpected": unexpected, "source": options.input_source}
            missing = [name for name, spec in expected_topics.items()
                       if spec["required"] and counts.get(name, 0) == 0]
            assert not missing, {"missing": missing, "counts": counts}
            # Read the saved payloads, rather than relying only on bag metadata.
            from mcap.reader import make_reader
            from collections import Counter
            from rclpy.serialization import deserialize_message
            from rosidl_runtime_py.utilities import get_message
            types = {name: get_message(spec["type"]) for name, spec in expected_topics.items()
                     if counts.get(name)}
            actual = Counter()
            for path in metadata.parent.glob("*.mcap"):
                with path.open("rb") as stream:
                    for _, channel, message in make_reader(stream).iter_messages():
                        deserialize_message(message.data, types[channel.topic])
                        actual[channel.topic] += 1
            assert dict(actual) == {name: count for name, count in counts.items() if count}, (actual, counts)
            if options.trace_dir:
                import shutil
                options.trace_dir.mkdir(parents=True, exist_ok=True)
                shutil.copytree(recording_root / "capture", options.trace_dir / "recording")
        observed = {message.fsm_state for message in statuses}
        assert ({"passive", "fixstand", tracking_state} | ({"velocity"} if has_velocity else set())) <= observed, observed
        assert actions and all(len(message.q_target) == len(reference_pose) and
                               all(math.isfinite(value) for value in message.q_target)
                               for message in actions)
        assert any(message.fsm_transitioned for message in statuses), [
            (message.control_step, message.fsm_state, message.fsm_transitioned)
            for message in statuses[-20:]]
        if options.body_only:
            assert not hand_commands
        else:
            assert hand_commands if use_raw else any(
                abs(message.joint_pos[0] - .6) < .02 for message in hand_commands)
        if options.with_retarget:
            assert received_references and all(message.asset == asset for message in received_references)
        print("Native C++ WBC + C++ simulator:", len(statuses), "statuses,",
              len(actions), "actions,", len(hand_commands), "hand commands; states:",
              ", ".join(sorted(observed)), "; recorder:", "saved" if recorder else "not requested")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        processes = (wbc, sim) + ((retarget,) if retarget else ())
        for process in processes:
            process.terminate()
        for process in processes:
            try:
                output, _ = process.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                output, _ = process.communicate()
            if output:
                if options.trace_dir:
                    name='wbc' if process is wbc else 'simulator' if process is sim else 'retarget'
                    (trace_path/(name+'.log')).write_text(output)
                print(output[-1500:], file=sys.stderr)
        if recorder and recorder.poll() is None:
            recorder.terminate()
            recorder.communicate(timeout=5)
        if recording_temp:
            recording_temp.cleanup()

        if options.trace_dir:
            import json
            import shutil
            shutil.copytree(trace_path, options.trace_dir, dirs_exist_ok=True)
            trace_tmp.cleanup()
            from rosidl_runtime_py.convert import message_to_ordereddict
            options.trace_dir.mkdir(parents=True,exist_ok=True)
            (options.trace_dir/'messages.json').write_text(json.dumps({
                name:[message_to_ordereddict(m) for m in values] for name,values in
                [('status',statuses),('action',actions),('state',simulator_states),
                 ('reference',received_references),('pico',sent_raw)]}))
            (options.trace_dir/'conditions.json').write_text(json.dumps({
                'elastic_band_enabled_during_sonic':not options.free_root,
                'robot_motion':str(options.robot_motion) if options.robot_motion else None,
                'reference_entry_yaw_rad':options.reference_entry_yaw,
                'requested_sonic_hold_s':options.sonic_hold_s},indent=2))


if __name__ == "__main__":
    main()
