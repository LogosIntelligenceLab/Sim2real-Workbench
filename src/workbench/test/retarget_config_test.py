"""Retarget selection and launch arguments; isolated ROS domain, no RobotIO."""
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
from urllib.error import HTTPError
from urllib.request import Request, urlopen


def check_launcher(root, base):
    fake = base / 'launcher'
    (fake / 'scripts').mkdir(parents=True)
    shutil.copy(root / 'scripts/robot.py', fake / 'scripts/robot.py')
    shutil.copytree(root / 'src/core/description/profiles', fake / 'src/core/description/profiles')
    shutil.copy(root / 'scripts/reference.sh', fake / 'scripts/reference.sh')
    (fake/'scripts/reference.sh').chmod(0o755)
    shutil.copy(root / 'scripts/load_runtime_env.sh', fake / 'scripts/load_runtime_env.sh')
    (fake / '.env').write_text('source "$root/scripts/load_runtime_env.sh"\nexport ROS_DOMAIN_ID=0 SIM2REAL_ROBOT_INTERFACE=lo\n')
    node = fake / 'install/robot_reference/lib/robot_reference/reference_node'
    node.parent.mkdir(parents=True)
    node.write_text(
        f'#!{sys.executable}\nimport json, os, sys\n'
        'print(json.dumps(dict(args=sys.argv[1:], domain=os.environ["ROS_DOMAIN_ID"], '
        'root=os.environ["ROBOT_RETARGET_CHECKPOINT_ROOT"],assets=os.environ.get("ROBOT_RETARGET_UMR_ASSETS"))))\n')
    node.chmod(0o755)
    env = {**os.environ, 'ROS_DOMAIN_ID': '226'}
    env.pop('SIM2REAL_INSTALL_ROOT', None)
    env.pop('ROBOT_RETARGET_UMR_ASSETS', None)
    env.pop('ROBOT_RETARGET_CHECKPOINT_ROOT', None)
    command = ['bash', str(fake / 'scripts/reference.sh'), '--initial-mode', 'retarget', '--retarget-config', 'umr.json', '--retarget-hands']
    result = json.loads(subprocess.check_output(command, env=env))
    assert result['domain'] == '226'
    assert result['root'] == str(fake / 'checkpoints') and result['assets'] is None
    assert result['args'][-3:] == ['--retarget-config', 'umr.json', '--retarget-hands']
    env['ROBOT_RETARGET_UMR_ASSETS'] = str(base / 'custom/manifest.json')
    assert json.loads(subprocess.check_output(command, env=env))['assets'] == env['ROBOT_RETARGET_UMR_ASSETS']


def main(binary, root):
    root = Path(root).resolve()
    with tempfile.TemporaryDirectory(prefix='workbench-retarget-') as directory:
        base = Path(directory)
        check_launcher(root, base)
        root = config_workspace(root, base)
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        # Keep live Reference cadence tests on domain 226 out of task discovery.
        env = {**os.environ, 'ROS_DOMAIN_ID': '184', 'ROS_LOCALHOST_ONLY': '1'}
        env.pop('CYCLONEDDS_URI', None)
        env['SIM2REAL_WORKSPACE'] = str(root)
        # Exercise switching from a runtime IK override to UMR across target/assembly selections.
        env['SIM2REAL_RETARGET_CONFIG'] = str(root / 'configs/robots/g1/retarget/gmr.json')
        command = [binary, '--host', '127.0.0.1', '--port', str(port),
                   '--state-dir', str(base / 'state'), '--collections-dir', str(base / 'collections')]
        config_dir = root / 'configs/robots/g1/retarget'
        fixture = config_dir / f'workbench-test-{secrets.token_hex(6)}.json'
        fixture.write_text(json.dumps({**json.loads((config_dir / 'umr.json').read_text()), 'workbench': {}}))
        link = fixture.with_name(fixture.stem + '-outside.json')
        (base / 'outside.json').write_text(fixture.read_text())
        link.symlink_to(base / 'outside.json')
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

        selection = dict(target='robot', assembly='g1_revo2', config='umr.json')
        try:
            initial = start()
            assert initial['retarget_config'] == 'gmr.json'
            assert initial['retarget_height_mode'] == 'optional'
            assert initial['retarget_configs'][:2] == ['gmr.json','umr.json']
            assert fixture.name in initial['retarget_configs']
            assert initial['retarget_configs'][2:] == sorted(initial['retarget_configs'][2:])
            assert 'calibration.json' not in initial['retarget_configs']
            assert link.name not in initial['retarget_configs']
            request('/api/retarget/config', selection)
            assert request()['retarget_height_mode'] == 'none'
            args = request()['modules']['retarget']['command']
            assert args[0] == str(root / 'scripts/reference.sh')
            assert args[args.index('--retarget-config') + 1] == str(config_dir / 'umr.json'), args
            assert '--body-only' not in args
            server.terminate()
            server.wait(timeout=5)
            assert start()['retarget_config'] == 'umr.json'
            for name in ['../umr.json', str(fixture), 'missing.json', link.name, 'calibration.json']:
                reject('/api/retarget/config', {**selection, 'config': name})
            reject('/api/retarget/config', {**selection, 'target': 'simulator'})
            reject('/api/retarget/config', {**selection, 'assembly': 'g1'})
            reject('/api/tasks/retarget/start', dict(request_id='stale', retarget_config='gmr.json'))
            # Control checks must see lifecycle state even if a status snapshot is cached.
            stat = Path(f'/proc/{os.getpid()}/stat').read_text()
            ticks = stat[stat.rfind(')') + 2:].split()[19]
            for task in ['retarget', 'planner', 'wbc', 'collection']:
                state_file = base / f'state/{task}.json'
                for phase in ['starting', 'running', 'stopping']:
                    state_file.write_text(json.dumps(dict(
                        pid=os.getpid(), identity=f'{os.getpid()}:{ticks}',
                        status=phase, started_unix_s=int(time.time()))))
                    reject('/api/retarget/config', {**selection, 'config': 'gmr.json'})
                state_file.unlink()
            for target, assembly in [('simulator', 'g1_revo2'), ('robot', 'g1'), ('simulator', 'g1')]:
                request('/api/target', dict(target=target, assembly=assembly))
                assert request()['retarget_config'] == 'gmr.json'
                request('/api/retarget/config', dict(target=target, assembly=assembly, config='umr.json'))
                args = request()['modules']['retarget']['command']
                assert args[args.index('--retarget-config') + 1] == str(config_dir / 'umr.json')
                assert ('--body-only' not in args) == (assembly == 'g1_revo2')
            request('/api/target', dict(target='robot', assembly='g1_revo2'))
            assert request()['retarget_config'] == 'umr.json'
            request('/api/retarget/config', {**selection, 'config': fixture.name})
            fixture.unlink()
            time.sleep(.15)
            status = request()
            assert status['retarget_config'] == fixture.name
            assert fixture.name not in status['retarget_configs']
            reject('/api/tasks/retarget/start', dict(request_id='deleted', retarget_config=fixture.name))
            print('Retarget IK/UMR selection, persistence, target/assembly isolation, arguments and lifecycle locks passed')
        finally:
            if server and server.poll() is None:
                server.terminate()
                server.wait(timeout=5)
            fixture.unlink(missing_ok=True)
            link.unlink(missing_ok=True)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
