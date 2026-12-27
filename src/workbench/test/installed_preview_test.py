"""Exercise installed preview with no src/, models from outside install/, or other modules."""
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[3]


def free_ports(count):
    sockets = [socket.socket() for _ in range(count)]
    try:
        for sock in sockets:
            sock.bind(('127.0.0.1', 0))
        return [sock.getsockname()[1] for sock in sockets]
    finally:
        for sock in sockets:
            sock.close()


def eventually(probe, seconds=40):
    limit = time.monotonic() + seconds
    while True:
        try:
            return probe()
        except (OSError, AssertionError):
            if time.monotonic() > limit:
                raise
            time.sleep(.25)


def main(root):
    # Keep the venv at its installation path (interpreter shebangs are absolute).
    (root / '.venv').symlink_to(ROOT / '.venv', target_is_directory=True)
    shutil.copy2(ROOT / '.env.example', root / '.env')
    for directory in ('configs', 'scripts'):
        shutil.copytree(ROOT / directory, root / directory, ignore=shutil.ignore_patterns('local', '__pycache__'))
    packages = {'robot_interfaces', 'robot_description', 'robot_common', 'robot_simulator',
                'robot_workbench', 'robot_hardware', 'robot_camera'}
    for path in (ROOT / 'install').iterdir():
        dest = root / 'install' / path.name
        dest.parent.mkdir(exist_ok=True)
        if path.is_file():
            shutil.copy2(path, dest)
        elif path.name in packages:
            shutil.copytree(path, dest, symlinks=True)
    assert not (root / 'src').exists() and not (root / 'checkpoints').exists()
    web, camera, viewer, state, command, control = free_ports(6)
    env = dict(os.environ, SIM2REAL_SIM_DOMAIN_ID='184', SIM2REAL_INSTALL_ROOT=str(root / 'install'),
               SIM2REAL_SIM_STATE_PORT=str(state), SIM2REAL_SIM_COMMAND_PORT=str(command),
               SIM2REAL_SIM_CONTROL_PORT=str(control), SIM2REAL_SIM_VIEWER_PORT=str(viewer),
               SIM2REAL_CAMERA_VIEWER_PORT=str(camera), SIM2REAL_ROBOT_INTERFACE='lo')
    for key in ('AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'PYTHONPATH'):
        env.pop(key, None)
    launcher = [root / 'scripts/services/workbench.sh', '--preset', 'preview',
                '--state-dir', root / ('state-' + 's' * 70), '--port', str(web)]
    server = subprocess.Popen(launcher, cwd=root, env=env)
    base = f'http://127.0.0.1:{web}'
    started = {}

    def api(path='status', data=None):
        payload = None if data is None else json.dumps(data).encode()
        with urlopen(Request(f'{base}/api/{path}', data=payload), timeout=20) as response:
            return json.load(response)

    def image():
        with urlopen(f'http://127.0.0.1:{camera}/stream.mjpg', timeout=5) as response:
            assert b'\xff\xd8\xff' in response.read(4096)

    try:
        status = eventually(api)
        assert status['target'] == 'simulator' and status['assembly'] == 'g1'
        assert api('preflight', {})['ready']
        for name in ('wbc', 'retarget', 'planner', 'collection', 'export'):
            assert not status['modules'][name]['active']
            assert status['modules'][name]['status'] == 'unavailable'
        with urlopen(base, timeout=10) as response:
            assert b'/assets/' in response.read()
        for name in ('controller-buttons', 'controller-hold', 'tracker-app', 'tracker-wear', 'xrobotoolkit'):
            with urlopen(f'{base}/assets/guide/pico/{name}.svg', timeout=10) as response:
                assert response.headers.get_content_type() == 'image/svg+xml'
                assert b'<svg' in response.read()
            assert not (root / f'install/robot_workbench/share/robot_workbench/web/assets/guide/pico/{name}.png').exists()
        for path, body in [('target', {'target': 'robot', 'assembly': 'g1'}),
                           ('tasks/wbc/start', {'request_id': 'missing'})]:
            try:
                api(path, body)
            except HTTPError as error:
                assert error.code == 409
            else:
                raise AssertionError(path)
        for task in ('simulator', 'camera'):
            result = api(f'tasks/{task}/start', {'request_id': f'preview-{task}'})
            started[task] = result['instance_id']
        eventually(image)
        with urlopen(f'http://127.0.0.1:{viewer}/', timeout=6) as response:
            assert response.status == 200
        print('Installed preview, G1 simulator and camera JPEG passed')
    except Exception:
        for task in started:
            print(task, api(f'logs/{task}')[-8:])
        raise
    finally:
        try:
            for task, instance in reversed(list(started.items())):
                if api()['modules'][task]['active']:
                    api(f'tasks/{task}/stop', {'request_id': f'stop-{task}', 'instance_id': instance})
            deadline = time.monotonic() + 15
            while any(api()['modules'][task]['active'] for task in started):
                if time.monotonic() > deadline:
                    raise TimeoutError('Preview tasks still active')
                time.sleep(.25)
        finally:
            server.terminate()
            server.wait(timeout=10)


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='lp-') as tmp:
        main(Path(tmp))
