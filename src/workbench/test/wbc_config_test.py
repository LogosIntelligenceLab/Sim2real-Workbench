"""Check YAML selection and launcher arguments without opening robot I/O."""
import json
import os
from pathlib import Path
from isolated_configs import config_workspace
import secrets
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import yaml
from urllib.error import HTTPError
from urllib.request import Request, urlopen


def check_launchers(root, base):
    fake = base / 'launchers'
    (fake / 'scripts').mkdir(parents=True)
    shutil.copy(root / 'scripts/robot.py', fake / 'scripts/robot.py')
    shutil.copytree(root / 'src/core/description/profiles', fake / 'src/core/description/profiles')
    (fake / 'configs/robots/g1').mkdir(parents=True)
    filename = 'test_default.yaml'
    (fake / 'configs/robots/g1/robot.yaml').write_text(json.dumps({'schema_version': 1, 'robot': 'g1', 'wbc_config': 'wbc/' + filename}))
    shutil.copy(root / 'scripts/load_runtime_env.sh', fake / 'scripts/load_runtime_env.sh')
    (fake / '.env').write_text('source "$root/scripts/load_runtime_env.sh"\nexport SIM2REAL_ROBOT_INTERFACE=test0\n')
    (fake / 'src/hardware/unitree').mkdir(parents=True)
    shutil.copy(root / 'src/hardware/unitree/prepare_control.sh', fake / 'src/hardware/unitree/')
    log = fake / 'calls.jsonl'
    for package, names in {
        'robot_wbc': ['wbc_node'],
        'robot_unitree': ['unitree_voice', 'unitree_release_motion', 'g1_io_sidecar'],
    }.items():
        directory = fake / 'install' / package / 'lib' / package
        directory.mkdir(parents=True)
        marker = fake / 'install' / package / 'share/ament_index/resource_index/packages' / package
        marker.parent.mkdir(parents=True)
        marker.touch()
        for name in names:
            executable = directory / name
            executable.write_text(
                f'#!{sys.executable}\nimport json, sys\n'
                f'with open({str(log)!r}, "a") as out: out.write(json.dumps(sys.argv) + "\\n")\n')
            if name == 'wbc_node':
                with executable.open('a') as out:
                    out.write("if '--check-live' in sys.argv and '--realtime' in sys.argv and 'on' in sys.argv: sys.exit(1)\n")
            executable.chmod(0o755)
    env = {**os.environ, 'XDG_STATE_HOME': str(base / 'empty-state')}
    # Only the fake packages may supply helpers, even when the host includes speech.
    env['AMENT_PREFIX_PATH'] = os.pathsep.join(str(p) for p in (fake / 'install').iterdir())
    env.pop('SIM2REAL_INSTALL_ROOT', None)
    config = fake / 'custom config.yml'
    for script, mode in [('wbc.sh', ['--run']), ('wbc.sh', ['--check']),
                         ('wbc.sh', ['--check-live']), ('simulator_wbc.sh', [])]:
        shutil.copy(root / 'scripts' / script, fake / 'scripts' / script)
        for body_only in (False, True):
            log.unlink(missing_ok=True)
            subprocess.run(['bash', str(fake / 'scripts' / script),
                            *(['--body-only'] if body_only else []), *mode], env=env, check=True)
            default_calls = [json.loads(line) for line in log.read_text().splitlines()]
            for args in default_calls:
                if Path(args[0]).name == 'wbc_node':
                    assert args[args.index('--config') + 1] == str(fake / 'configs/robots/g1/wbc' / filename), args
                    assert args[args.index('--motion-ros-asset') + 1] == ('g1_29dof' if body_only else 'g1_29dof_revo2'), args
        log.unlink(missing_ok=True)
        # Explicit config must win even when --body-only appears later.
        command = ['bash', str(fake / 'scripts' / script), '--config', str(config),
                   '--body-only', *mode, '--realtime', 'off']
        subprocess.run(command, env=env, check=True)
        calls = [json.loads(line) for line in log.read_text().splitlines()]
        nodes = [args for args in calls if Path(args[0]).name == 'wbc_node']
        assert len(nodes) == (2 if mode == ['--run'] else 1), calls
        for args in nodes:
            assert args[args.index('--config') + 1] == str(config), args
            assert args[args.index('--motion-ros-asset') + 1] == 'g1_29dof', args
            assert args[args.index('--realtime') + 1] == 'off', args
        if mode == ['--run']:
            assert '--check-live' in nodes[0] and '--check-live' not in nodes[1], calls
            # A rejected probe must stop the launcher before LowState, release or control.
            log.unlink()
            result = subprocess.run(['bash', str(fake / 'scripts' / script), '--run',
                                     '--config', str(config), '--realtime', 'on'], env=env)
            rejected = [json.loads(line) for line in log.read_text().splitlines()]
            assert result.returncode == 1 and len(rejected) == 1 and '--check-live' in rejected[0], rejected
            # A selected model may be installed without the shared speech service.
            helper = fake / 'install/robot_unitree/lib/robot_unitree/unitree_voice'
            helper.rename(helper.with_suffix('.off'))
            log.unlink()
            launcher = fake / 'scripts' / script
            subprocess.run(['bash', launcher, '--run'], env=env, check=True)
            calls = [json.loads(line) for line in log.read_text().splitlines()]
            assert '--no-voice-prompts' not in calls[-1] and '--voice-helper' not in calls[-1], calls
            log.unlink()
            result = subprocess.run(['bash', launcher, '--voice-helper', helper, '--run'],
                                    env=env, capture_output=True)
            assert result.returncode == 2 and not log.exists()
            helper.with_suffix('.off').rename(helper)
        result = subprocess.run(['bash', str(fake / 'scripts' / script), '--config'],
                                env=env, capture_output=True)
        assert result.returncode == 2, result


def main(binary, root):
    root = Path(root).resolve()
    with tempfile.TemporaryDirectory(prefix='workbench-config-') as directory:
        base = Path(directory)
        check_launchers(root, base)
        root = config_workspace(root, base)
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        command = [binary, '--host', '127.0.0.1', '--port', str(port),
                   '--state-dir', str(base / 'state'), '--collections-dir', str(base / 'collections')]
        env = {**os.environ, 'ROS_DOMAIN_ID': str(100 + secrets.randbelow(100)),
               'ROS_LOCALHOST_ONLY': '1'}
        env.pop('CYCLONEDDS_URI', None)
        env.pop('SIM2REAL_RETARGET_CONFIG', None)
        env['SIM2REAL_WORKSPACE'] = str(root)
        config_dir = root / 'configs/robots/g1/wbc'
        fixture = config_dir / f'workbench-test-{secrets.token_hex(6)}.yml'
        link = fixture.with_suffix('.yaml')
        fixture.write_text((config_dir / 'mimiclite_v1_1.yaml').read_text())
        link.symlink_to(base / 'outside.yaml')
        (base / 'outside.yaml').write_text('robot: g1\n')
        server = None

        def request(path='/api/status', body=None):
            req = Request(f'http://127.0.0.1:{port}{path}',
                          data=None if body is None else json.dumps(body).encode(),
                          headers={'Content-Type': 'application/json'})
            with urlopen(req, timeout=5) as response:
                return json.load(response)

        def reject(path, body):
            try:
                request(path, body)
            except HTTPError as error:
                assert error.code == 409, error
                return
            raise AssertionError(f'accepted invalid operation: {path} {body}')

        def start():
            nonlocal server
            server = subprocess.Popen(command, env=env, stdout=subprocess.DEVNULL)
            for _ in range(100):
                try:
                    return request()
                except OSError:
                    time.sleep(.05)
            raise AssertionError('server did not start')

        selection = {'target': 'robot', 'assembly': 'g1_revo2', 'config': fixture.name}
        try:
            initial = start()
            retarget = initial['modules']['retarget']['command']
            assert retarget[retarget.index('--retarget-config') + 1] == str(root / 'configs/robots/g1/retarget/gmr.json'), retarget
            recorder = initial['modules']['collection']['command']
            assert Path(recorder[recorder.index('--config') + 1]).name == 'robot.yaml', recorder
            assert initial['wbc_config'] == 'mimiclite_v1_1.yaml', initial
            assert fixture.name in initial['wbc_configs'] and link.name not in initial['wbc_configs']
            assert initial['wbc_configs'] == sorted(initial['wbc_configs'])
            install = Path(env.get('SIM2REAL_INSTALL_ROOT', root / 'install'))
            node = install / 'robot_wbc/lib/robot_wbc/wbc_node'
            description = json.loads(subprocess.check_output([node, '--describe'], env=env))
            available = {entry['id'] for entry in description['backends'] if 'g1' in entry['robots']}
            for name in initial['catalog']['policies']:
                profile = yaml.safe_load((config_dir / name).read_text())
                required = {p['backend'] for p in profile['policies'].values()}
                assert (name in initial['wbc_configs']) == required.issubset(available), name
            request('/api/wbc/config', selection)
            assert request()['wbc_config'] == fixture.name
            args = request()['modules']['wbc']['command']
            assert args[args.index('--config') + 1] == str(fixture), args
            server.terminate()
            assert server.wait(timeout=5) == 0
            assert start()['wbc_config'] == fixture.name, 'restart forgot selection'
            for name in ['../config/mimiclite_v1_1.yaml', str(fixture), 'missing.yaml', link.name, 'invalid.txt']:
                reject('/api/wbc/config', {**selection, 'config': name})
            reject('/api/wbc/config', {**selection, 'assembly': 'g1'})
            # Control must inspect live state, even if the display cache says idle.
            stat = Path(f'/proc/{os.getpid()}/stat').read_text()
            ticks = stat[stat.rfind(')') + 2:].split()[19]
            for phase in ['starting', 'running', 'stopping']:
                state = {'pid': os.getpid(), 'identity': f'{os.getpid()}:{ticks}',
                         'status': phase, 'started_unix_s': int(time.time())}
                (base / 'state/wbc.json').write_text(json.dumps(state))
                reject('/api/wbc/config', {**selection, 'config': 'mimiclite_v1_1.yaml'})
            (base / 'state/wbc.json').unlink()
            request('/api/target', {'target': 'simulator', 'assembly': 'g1_revo2'})
            assert request()['wbc_config'] == 'mimiclite_v1_1.yaml'
            assert '--root-state' not in request()['modules']['simulator']['command']
            shared_sim_command = request()['modules']['simulator']['command']
            assert '--dynamics-config' not in shared_sim_command
            for name in initial['catalog']['policies']:
                if name not in initial['wbc_configs']:
                    reject('/api/wbc/config', {**selection, 'target': 'simulator', 'config': name})
                    continue
                request('/api/wbc/config', {**selection, 'target': 'simulator', 'config': name})
                status = request()
                assert status['modules']['simulator']['command'] == shared_sim_command
                args = status['modules']['wbc']['command']
                assert args[args.index('--config') + 1] == str(config_dir / name)
            sim_dir=base/'state/simulator';sim_dir.mkdir(exist_ok=True)
            fake_sim=sim_dir/'simulator.json'
            fake_sim.write_text(json.dumps({'pid':os.getpid(),'identity':f'{os.getpid()}:{ticks}',
                'status':'running','started_unix_s':int(time.time()),'command':shared_sim_command}))
            for config in ('anchor_1.yaml', 'mimiclite_v1_1.yaml'):
                if config in initial['wbc_configs']:
                    request('/api/wbc/config', {**selection, 'target': 'simulator', 'config': config})
            fake_sim.unlink()
            request('/api/wbc/config', {**selection, 'target': 'simulator'})
            request('/api/target', {'target': 'robot', 'assembly': 'g1'})
            assert request()['wbc_config'] == 'mimiclite_v1_1.yaml'
            body_status = request()
            assert '--body-only' in body_status['modules']['wbc']['command']
            assert '--body-only' in body_status['modules']['collection']['command']
            assert body_status['reference_mode'] == 'retarget'
            assert body_status['policy']['control_input'] == 'robot_reference'
            request('/api/target', {'target': 'robot', 'assembly': 'g1_revo2'})
            assert request()['wbc_config'] == fixture.name
            reject('/api/tasks/wbc/start', {'request_id': 'stale-config', 'wbc_config': 'mimiclite_v1_1.yaml'})
            fixture.unlink()
            time.sleep(.15)
            missing = request()
            assert missing['wbc_config'] == fixture.name and fixture.name not in missing['wbc_configs']
            # Deleted selection must fail before any launcher or robot I/O.
            reject('/api/tasks/wbc/start', {'request_id': 'missing-config', 'wbc_config': fixture.name})
            request('/api/wbc/config', {**selection, 'config': 'mimiclite_v1_1.yaml'})
            # Summaries created before profile merging must remain resumable.
            # Build the expected legacy topic set by assembly, independently of
            # the requires_hands annotations consumed by the C++ loaders.
            for target, profile, filename in [('robot', 'full', 'robot.yaml'),
                                              ('simulator', 'sim', 'simulator.yaml')]:
                for assembly in ['g1', 'g1_revo2']:
                    request('/api/target', {'target': target, 'assembly': assembly})
                    collection_command = request()['modules']['collection']['command']
                    resolved = Path(collection_command[collection_command.index('--config') + 1])
                    assert resolved.name == filename, collection_command
                    for invalid in ['preview', 'sim_basic', 'sim' if target == 'robot' else 'full']:
                        reject(f'/api/collection/validate?session=unused&profile={invalid}', None)
                        reject('/api/tasks/collection/start', {
                            'request_id': f'rejected-{invalid}', 'profile': invalid,
                            'session': 'unused', 'collections_dir': str(base / 'collections'),
                        })
                    expected = json.loads(resolved.read_text())
                    assert ('/hand/left/state' in expected['topics'] or '/sim/hand/left/state' in expected['topics']) == (assembly != 'g1')
                    # Archives made before layout binding only kept the filtered topics.
                    for field in ('robot', 'asset', 'hand_id', 'hand_driver', 'hand_joints', 'motor_ids', 'joint_names'):
                        expected.pop(field, None)
                    name = f'{profile}_{assembly}'
                    for topic in ('/pico/body_raw', '/robot/body',
                                  '/camera/left_wrist_rgb/image_raw/compressed', '/camera/left_wrist_rgb/frame_metadata',
                                  '/camera/right_wrist_rgb/image_raw/compressed', '/camera/right_wrist_rgb/frame_metadata'):
                        if topic in expected['topics']:
                            expected['topics'][topic]['required'] = True
                    output = base / 'collections' / name
                    (output / 'episodes').mkdir(parents=True)
                    (output / 'collection.json').write_text(json.dumps({
                        'format': 'raw_ros_episodes_v2', 'profile': expected, 'episodes': [], 'phase': 'finished'}))
                    url = f'/api/collection/validate?session={name}&resume=true&profile={profile}'
                    assert request(url)['output'] == str(output)
                    request('/api/target', {'target': target, 'assembly': 'g1_revo2' if assembly == 'g1' else 'g1'})
                    reject(url, None)
            server.terminate()
            assert server.wait(timeout=5) == 0
            # A retired selection must never silently substitute a different controller.
            saved = base / 'state/wbc-config-robot-g1_revo2.json'
            saved.write_text(json.dumps({'config': 'deleted-custom.yml'}))
            start()
            request('/api/target', {'target': 'robot', 'assembly': 'g1_revo2'})
            assert request()['wbc_config'] == 'deleted-custom.yml'
            reject('/api/tasks/wbc/start', {'request_id': 'deleted', 'wbc_config': 'deleted-custom.yml'})
            assert json.loads(saved.read_text())['config'] == 'deleted-custom.yml'
        finally:
            if server and server.poll() is None:
                server.terminate()
                server.wait(timeout=5)
            fixture.unlink(missing_ok=True)
            link.unlink(missing_ok=True)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
