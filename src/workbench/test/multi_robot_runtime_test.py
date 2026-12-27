"""Two simultaneous Workbench instances select independent robot profiles; no control starts."""
import importlib.util
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import yaml
from isolated_configs import config_workspace
from urllib.error import HTTPError
from urllib.request import Request, urlopen


def main(binary, directory):
    root = Path(directory).resolve()
    spec = importlib.util.spec_from_file_location('runtime', root / 'scripts/runtime.py')
    runtime = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runtime)
    processes = []
    with tempfile.TemporaryDirectory(prefix='multi-robot-') as temporary:
        sys.path.insert(0, str(root / 'scripts/test'))
        from with_test_body import register
        register(Path(temporary) / 'prefix')
        root = config_workspace(root, Path(temporary))
        lab = root / 'configs/robots/lab_bot'
        (lab / 'retarget').mkdir(parents=True)
        instance = yaml.safe_load((root / 'configs/robots/g1/robot.yaml').read_text())
        instance.update(robot='lab_bot', instance='lab_bot')
        for key in ('wbc_config', 'workbench', 'planner_config'):
            instance.pop(key)
        (lab / 'robot.yaml').write_text(yaml.safe_dump(instance))
        (lab / 'reference.yaml').write_text('robot: lab_bot\n')
        (lab / 'retarget/gmr.json').write_text(json.dumps(dict(robot='lab_bot', backend='ik', schema='sim2real_native_retarget_v1')))
        template = root / 'src/hardware/examples/demo_bot/configs/recorder.yaml'
        spec = yaml.safe_load(template.read_text())
        spec.update(robot='lab_bot', profiles={'default': {'label': 'Lab'}})
        (lab / 'recorder.yaml').write_text(yaml.safe_dump(spec))
        try:
            endpoints = {}
            for domain, robot in enumerate(('g1', 'lab_bot'), 184):
                command, env = runtime.compose(root / f'configs/robots/{robot}/robot.yaml', 'workbench')
                with socket.socket() as free:
                    free.bind(('127.0.0.1', 0))
                    port = free.getsockname()[1]
                command[command.index('--port') + 1] = str(port)
                command[command.index('--state-dir') + 1] = str(Path(temporary) / robot)
                env.update(SIM2REAL_WORKSPACE=str(root), ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General></Domain></CycloneDDS>')
                processes.append(subprocess.Popen([binary, '--host', '127.0.0.1', *command[1:], '--collections-dir', str(Path(temporary) / (robot + '-data'))], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
                endpoints[robot] = port

            def api(robot, path='/api/status', body=None):
                request = Request(f'http://127.0.0.1:{endpoints[robot]}{path}', data=None if body is None else json.dumps(body).encode(), headers={'Content-Type': 'application/json'})
                with urlopen(request, timeout=5) as reply:
                    return json.load(reply)

            for robot in endpoints:
                deadline = time.monotonic() + 10
                while True:
                    try:
                        status = api(robot)
                        break
                    except OSError:
                        assert time.monotonic() < deadline
                        time.sleep(.05)
                collection=status['modules']['collection']['command']
                profile=Path(collection[collection.index('--config')+1])
                assert yaml.safe_load(profile.read_text())['ros_domain_id'] == (184 if robot=='g1' else 185)
                assert yaml.safe_load(profile.read_text())['robot'] == robot
                assert status['retarget_config'] == 'gmr.json'
                assert str(root / f'configs/robots/{robot}/retarget/gmr.json') in status['modules']['retarget']['command']
                assert ('no_camera' in status['recorder_presets']) == (robot == 'g1')
                assert status['robot'] == robot
                assert status['body_joint_count'] == (29 if robot == 'g1' else 24)
            # With an isolated domain both G1 assemblies generate a file from
            # simulator.yaml. Switching must not change a previous command's input.
            profiles = {}
            for assembly in ('g1_revo2', 'g1', 'g1_revo2'):
                api('g1', '/api/target', dict(target='simulator', assembly=assembly))
                current = api('g1')
                command = current['modules']['collection']['command']
                profile = Path(command[command.index('--config') + 1])
                assert profiles.setdefault(assembly, profile) == profile
                assert ('--body-only' in command) == (assembly == 'g1')
                for selected, path in profiles.items():
                    saved = yaml.safe_load(path.read_text())
                    assert saved['ros_domain_id'] == 184
                    hands = {name for name in saved['topics'] if name.startswith('/sim/hand/')}
                    expected = {f'/sim/hand/{side}/{topic}' for side in ('left', 'right')
                                for topic in ('state', 'command')}
                    assert hands == (expected if selected == 'g1_revo2' else set()), (path, hands)
            before = api('g1')
            api('lab_bot', '/api/retarget/config', {'target': 'robot', 'assembly': 'lab_bot', 'config': 'gmr.json'})
            assert api('lab_bot')['retarget_config'] == 'gmr.json'
            assert api('g1')['retarget_config'] == before['retarget_config']
            try:
                api('lab_bot', '/api/retarget/config', {'target': 'robot', 'assembly': 'lab_bot', 'config': 'umr.json'})
            except HTTPError as error:
                assert error.code == 409
            else:
                raise AssertionError('Mixed robot configuration was accepted')
            assert all(process.poll() is None for process in processes)
            print('G1/lab_bot simultaneous instances, independent selections and incompatible-config rejection passed')
        finally:
            for process in processes:
                process.terminate()
            for process in processes:
                process.wait(timeout=10)


if __name__ == '__main__':
    main(*sys.argv[1:])
