"""Check the effective DDS configuration saved by the recorder on loopback."""
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import tempfile


def main():
    executable = sys.argv[1]
    setup = Path(__file__).resolve().parents[4] / 'scripts/ros_dds_env.sh'
    env = dict(os.environ, SIM2REAL_ROBOT_INTERFACE='lo', ROS_DOMAIN_ID='204')
    ros, hardware = subprocess.check_output(
        ['bash', '-ec', 'source "$1"; printenv CYCLONEDDS_URI SIM2REAL_HARDWARE_CYCLONEDDS_URI',
         'test', str(setup)], text=True, env=env).splitlines()
    env.update(ROS_LOCALHOST_ONLY='0', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
               SIM2REAL_ROS_CYCLONEDDS_URI=ros, SIM2REAL_HARDWARE_CYCLONEDDS_URI=hardware)
    custom = ros.replace('>spdp<', '>false<')
    assert len({ros, hardware, custom}) == 3
    for topic, multicast, initial, expected in [('/lowstate', True, ros, hardware),
                                     ('/other/state', True, ros, hardware),
                                     ('/lowstate', False, ros, ros),
                                     ('/lowstate', True, custom, custom)]:
        with tempfile.TemporaryDirectory() as folder:
            profile = Path(folder) / 'profile.yaml'
            output = Path(folder) / 'collection'
            profile.write_text('schema_version: 2\nros_domain_id: 204\ntopics:\n'
                               f'  {topic}:\n    type: std_msgs/msg/String\n'
                               f'    hardware_multicast: {str(multicast).lower()}\n    required: true\n    retained: false\n')
            with subprocess.Popen([executable, '--config', profile, '--output', output],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                  env=dict(env, CYCLONEDDS_URI=initial)) as proc:
                try:
                    for state, command in [('idle', 'start'), ('record', 'stop')]:
                        assert select.select([proc.stdout], [], [], 10)[0], state
                        assert json.loads(proc.stdout.readline())['state'] == state
                        proc.stdin.write(command + '\n')
                        proc.stdin.flush()
                    assert proc.wait(timeout=10) == 0
                finally:
                    if proc.poll() is None:
                        proc.kill()
            run = next(output.glob('runs/*/provenance.json'))
            actual = json.loads(run.read_text())['environment']
            assert actual['CYCLONEDDS_URI'] == expected, (topic, actual)
            assert actual['ROS_DOMAIN_ID'] == '204'


if __name__ == '__main__':
    main()
