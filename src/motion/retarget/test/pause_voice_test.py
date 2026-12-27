"""Exercise VR pause/resume speech with an isolated ROS domain and fake G1 TTS."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "scripts/test"))
from voice_fixture import voice_fixture

os.environ.update(ROS_DOMAIN_ID='214', ROS_LOCALHOST_ONLY='1')
os.environ.pop('CYCLONEDDS_URI', None)

import rclpy
from robot_interfaces.msg import HumanBodyReference, PicoBody, VrInput
from human_fixture import body


def main(binary, config):
    with tempfile.TemporaryDirectory(prefix='retarget-pause-voice-') as directory, voice_fixture(directory) as (env, spoken):
        base = Path(directory)
        names = json.loads(Path(config).read_text())['body_joint_names']
        poses = [float(value) for pose in body(0) for value in pose]
        rclpy.init()
        node = rclpy.create_node('retarget_pause_voice_test')
        raw_pub = node.create_publisher(PicoBody, '/pico/body_raw', 8)
        vr_pub = node.create_publisher(VrInput, '/pico/controllers', 8)
        humans = []
        node.create_subscription(HumanBodyReference, '/robot/body', humans.append, 8)
        sequence = 0
        stream = str(uuid.uuid4())

        def prompts():
            return spoken.read_text().splitlines() if spoken.exists() else []

        def pump(seconds, button=None, with_body=True):
            nonlocal sequence
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                stamp, tick = time.time_ns(), time.monotonic_ns()
                raw = PicoBody()
                raw.header.stamp.sec, raw.header.stamp.nanosec = divmod(stamp, 10**9)
                raw.header.frame_id = 'pico_sdk_unity'
                raw.stream_id, raw.sequence = stream, sequence
                raw.sample_timestamp_ns = raw.body_timestamp_ns = tick
                raw.joint_names, raw.joint_poses = names, poses
                vr = VrInput()
                vr.header.stamp = raw.header.stamp
                vr.stream_id, vr.sequence = stream, sequence
                vr.sample_timestamp_ns = vr.read_timestamp_ns = tick
                vr.left_valid = vr.right_valid = True
                if button:
                    setattr(vr, button, True)
                if with_body:
                    raw_pub.publish(raw)
                vr_pub.publish(vr)
                sequence += 1
                rclpy.spin_once(node, timeout_sec=.005)
                time.sleep(.01)

        def click(button, with_body=True):
            pump(.15, button, with_body)
            pump(.35, with_body=with_body)

        try:
            for enabled in (True, False):
                humans.clear()
                spoken.write_text('')
                command = [binary, '--config', config, '--no-viewer',
                           '--actual-human-height', '1.8',
                           '--min-link-height-align-strategy', 'none']
                if not enabled:
                    command.append('--no-voice-prompts')
                with (base / f'retarget-{enabled}.log').open('w+') as log:
                    child = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
                    try:
                        pump(1.5, with_body=False)
                        # Ignored requests before a body exists must stay silent.
                        click('left_axis_click', with_body=False)
                        click('right_axis_click', with_body=False)
                        assert prompts() == [], prompts()
                        deadline = time.monotonic() + 10
                        while len(humans) < 3 and time.monotonic() < deadline:
                            pump(.2)
                            assert child.poll() is None, 'Retarget exited'
                        assert len(humans) >= 3 and not humans[-1].paused
                        click('left_axis_click')
                        assert humans[-1].paused
                        expected = ['已暂停。'] if enabled else []
                        assert prompts() == expected, prompts()
                        click('left_axis_click')
                        assert humans[-1].paused and prompts() == expected, prompts()
                        click('right_axis_click')
                        assert not humans[-1].paused
                        if enabled:
                            expected.append('已恢复。')
                        assert prompts() == expected, prompts()
                        click('right_axis_click')
                        assert not humans[-1].paused and prompts() == expected, prompts()
                    except Exception:
                        log.flush()
                        log.seek(0)
                        print(log.read(), file=sys.stderr)
                        raise
                    finally:
                        child.send_signal(signal.SIGINT)
                        try:
                            child.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            child.kill()
                            child.wait()
                pump(.2, with_body=False)
        finally:
            node.destroy_node()
            rclpy.shutdown()
        print('Pause/resume speech, ignored/repeated requests and disabled voice passed')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
