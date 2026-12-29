#!/usr/bin/env python3
"""Create a reviewed-file-list candidate from a commit. Never package a working tree."""
import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import re
import subprocess
import tarfile
import tempfile
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parents[1]
PREFIX = 'Sim2Real'
BLOCKED = ('.git/', '.env/', '.venv/', 'checkpoints/', 'build/', 'install/', 'log/', 'data/', 'out/',
           'configs/local/', 'src/hardware/hand/vendor/brainco_sdk/', 'src/hardware/hand/vendor/include/',
           'src/control/wbc/vendor/wheels/', 'src/control/wbc/python/',
           'src/hardware/pico/xr_service/vendor/RoboticsService/')
PRIVATE_EXTENSIONS = {'.onnx', '.ckpt', '.whl', '.pth', '.pt', '.safetensors', '.mcap', '.bag',
                      '.key', '.pem', '.p12', '.pfx', '.jks', '.keystore', '.pcap', '.pcapng',
                      '.db3', '.engine', '.plan', '.env', '.so', '.a'}
PRIVATE_NAMES = {'.env', '.ssh', '.aws', '.netrc', '.npmrc', '.pypirc', 'id_rsa', 'id_ed25519',
                 'id_ecdsa', 'id_dsa', 'credentials.json', 'authorized_keys'}
PRIVATE_KEY = re.compile(rb'-----BEGIN (?:[A-Z0-9]+ )*PRIVATE KEY-----')
# Public documentation images are reviewed visually, including embedded device information.
REVIEWED_IMAGES = {
    'docs/assets/workbench.png': '8b413759bec5e1763f4a4401242d132c8e1c1e5028bb2cc5334a2a250cceed55',
}

G1_CAMERA_PARTS = {
    'hardware/g1/head_camera/head_camera_holder.stl',
    'hardware/g1/head_camera/head_camera_holder+.stl',
    'hardware/g1/wrist_camera/upper_ring_1.stl',
    'hardware/g1/wrist_camera/upper_ring_2.stl',
    'hardware/g1/wrist_camera/lower_ring.stl',
    'hardware/g1/wrist_camera/camera_cover.stl',
    'hardware/g1/wrist_camera/back_plate.stl',
    'hardware/g1/wrist_camera/cable_clamp.stl',
}


def check_path(path):
    name = str(path)
    if (path.is_absolute() or '..' in path.parts or name.startswith(BLOCKED)
            or path.suffix.lower() in PRIVATE_EXTENSIONS
            or any(part.lower() in PRIVATE_NAMES for part in path.parts)
            or path.name.lower().startswith(('id_rsa_', 'id_ed25519_'))
            or (path.name.lower().startswith('.env.') and name != '.env.example')
            or (path.suffix.lower() in {'.png', '.jpg', '.jpeg', '.webp', '.gif'} and name not in REVIEWED_IMAGES)):
        raise ValueError(f'Unexpected archive entry: {name}')


def check_content(path, raw):
    digest = hashlib.sha256(raw).hexdigest()
    if str(path) in REVIEWED_IMAGES:
        if digest != REVIEWED_IMAGES[str(path)]:
            raise ValueError(f'Review changed screenshot before shipping: {path}')
    elif str(path) in G1_CAMERA_PARTS or (
            path.suffix.lower() == '.stl' and str(path).startswith('src/core/description/models/')):
        # The source meshes use binary STL: header, triangle count, then 50 bytes per triangle.
        if len(raw) != 84 + 50 * int.from_bytes(raw[80:84], 'little'):
            raise ValueError(f'Invalid binary STL: {path}')
    elif b'\0' in raw or raw.startswith((b'\x7fELF', b'!<arch>\n', b'\x89PNG', b'\xff\xd8\xff', b'GIF8')):
        raise ValueError(f'Unlisted binary: {path}')
    if path.name == 'package.xml':
        licenses = [(item.text or '').strip() for item in ElementTree.fromstring(raw).findall('license')]
        if not licenses or any(value in ('', 'LicenseRef-Pending') for value in licenses):
            raise ValueError(f'Missing or pending ROS package license: {path}')
    if PRIVATE_KEY.search(raw):
        raise ValueError(f'Private key marker in {path}')
    if raw.startswith(b'version https://git-lfs.github.com/spec/v1'):
        raise ValueError(f'Unresolved Git LFS file: {path}')
    return digest


def inspect(archive):
    files = {}
    drivers = set()
    with tarfile.open(archive, 'r:gz') as tar:
        for item in tar:
            path = PurePosixPath(item.name).relative_to(PREFIX)
            name = str(path)
            if item.isdir():
                continue
            check_path(path)
            if item.issym():
                target = PurePosixPath(item.linkname)
                if target.is_absolute() or '..' in target.parts:
                    raise ValueError(f'Inspect symlink before shipping: {name}')
                files[name] = {'link': str(target)}
                continue
            if not item.isfile():
                raise ValueError(f'Unexpected file type: {name}')
            raw = tar.extractfile(item).read()
            files[name] = {'sha256': check_content(path, raw), 'size': len(raw)}
            if path.match('configs/robots/*/services/drivers.json'):
                drivers.update('src/hardware/' + entry for entry in json.loads(raw))
    required = {'README.md', 'LICENSE', 'THIRD_PARTY.md', 'src/workbench/UPSTREAM_LICENSE',
                'install.sh', 'uv.lock', '.env.example',
                'scripts/init_local_configs.sh', 'scripts/services/config.sh', 'scripts/robot.py', 'scripts/ros_dds_env.sh',
                'scripts/templates/runtime.env.example', 'src/hardware/camera/drivers/uvc/s858-uvc.conf',
                'src/hardware/unitree/prepare_control.sh', 'src/hardware/examples/demo_bot/robot.json', 'src/core/description/README.md',
                'src/core/description/profiles/hands/g1_revo2.json',
                'src/core/description/profiles/devices/revo2.json',
                'src/core/description/profiles/mappings/revo2_ik.json',
                'src/core/description/prepare_assemblies.py',
                'src/motion/retarget/include/retarget/hand_mapper.hpp',
                'src/motion/hand_mapping/include/hand_mapping/mapper.hpp',
                'src/motion/ik_common/vendor/daqp/LICENSE',
                'src/motion/reference/examples/g1/human_standing.json', 'src/motion/planner/examples/g1/standing.txt',
                'src/workbench/frontend/package-lock.json', 'src/hardware/pico/xr_service/vendor/UPSTREAM.json',
                'src/hardware/pico/xr_service/vendor/LICENSE', 'src/hardware/pico/xr_service/vendor/THIRD_PARTY_NOTICE.txt',
                'src/motion/planner/include/planner/replay_reader.hpp',
                'src/core/common/include/common/backend.hpp',
                'src/motion/planner/include/planner/backend.hpp',
                'src/motion/retarget/include/retarget/backend.hpp',
                'src/motion/reference/include/reference/vla_backend.hpp'}
    required.update('src/hardware/examples/demo_bot/' + name for name in
                    ('planner.cpp', 'planner.yaml', 'retarget.cpp', 'pitch.json', 'vla.cpp', 'vla.yaml',
                     'assemble.py', 'two_axis.json', 'vla_two_axis.yaml', 'grip.json'))
    modules = (
        'core/common', 'core/interfaces', 'core/description',
        'motion/human_input', 'motion/hand_mapping', 'motion/ik_common', 'motion/retarget', 'motion/smr', 'motion/planner', 'motion/reference',
        'control/wbc', 'simulation/simulator', 'workbench', 'data/recorder', 'data/dataset_tools',
        'hardware/common', 'hardware/examples/demo_bot', 'hardware/camera/examples/pattern', 'hardware/hand/examples/two_axis',
        'hardware/temperature', 'hardware/voice',
        'hardware/unitree', 'hardware/unitree_hg', 'hardware/camera', 'hardware/hand', 'hardware/pico/video_sender',
    )
    for module in modules:
        required.update(f'src/{module}/{name}' for name in ('package.xml', 'CMakeLists.txt'))
    unexpected = {path for path in files if path.endswith('/package.xml')} - required
    unexpected.discard('src/control/wbc/examples/demo_tracker/package.xml')
    if unexpected:
        raise ValueError(f'Unlisted ROS packages: {sorted(unexpected)}')
    required.update(drivers)
    required.update(REVIEWED_IMAGES)
    required.update(G1_CAMERA_PARTS)
    required.update({'docs/checkpoints.md', 'docs/checkpoints.zh-CN.md', 'src/control/wbc/scripts/README.md'})
    required.update({'README.zh-CN.md', 'docs/workbench.md', 'docs/workbench.zh-CN.md',
                     'docs/deployment.md', 'docs/simulation.md', 'src/control/wbc/scripts/realtime_helper.py'})
    required.update(f'src/workbench/frontend/public/assets/guide/pico/{asset}.svg'
                    for asset in ('controller-buttons', 'controller-hold', 'tracker-wear', 'tracker-app', 'xrobotoolkit'))
    required.update(f'configs/robots/g1/{name}' for name in (
        'robot.yaml', 'reference.yaml', 'recorder.yaml', 'export.yaml',
        'inference/robot.yaml', 'inference/simulator.yaml',
        'services/drivers.json', 'services/cameras.yaml.example', 'services/camera-viewer.yaml.example',
        'services/hands.yaml.example', 'services/pico-video.yaml.example', 'services/voice.yaml.example',
        'services/temperature.yaml.example'))
    required.add("cmake/Sim2RealProfiles.cmake")
    required.update({
        'scripts/templates/robot.env.example', 'scripts/templates/robots/g1.env.example',
        'src/hardware/examples/demo_bot/configs/robot.yaml',
        'src/hardware/examples/demo_bot/configs/recorder.yaml', 'src/hardware/examples/demo_bot/configs/export.yaml',
        'configs/robots/g1/retarget/smr.json', 'src/motion/smr/tools/prepare_stream.py',
        'src/motion/smr/tools/g1.json', 'src/motion/smr/src/arm_projection.cpp',
        'src/motion/smr/src/contract.hpp.in', 'src/motion/smr/test/contract_test.cpp',
        'src/motion/planner/tools/build_engine.py',
        'src/motion/planner/examples/g1/replay.yaml', 'src/motion/reference/test/fixtures/g1/reference.yaml',
        'src/workbench/examples/g1/presets.json',
    })
    for group, suffixes in [('wbc', ('.yaml', '.yml')), ('planner', ('.yaml', '.yml')),
                            ('retarget', ('.json',)), ('inference', ('.yaml', '.yml'))]:
        if not any(p.startswith(f'configs/robots/g1/{group}/') and p.endswith(suffixes) for p in files):
            raise ValueError(f'Missing {group} profiles')
    missing = required - files.keys()
    if missing:
        raise ValueError(f'Incomplete archive, missing {sorted(missing)}')
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ref', default='HEAD', help='Committed revision to export')
    parser.add_argument('--output', type=Path, default=ROOT / 'out/source')
    args = parser.parse_args()
    revision = subprocess.check_output(
        ['git', 'rev-parse', '--verify', '--end-of-options', args.ref + '^{commit}'],
        cwd=ROOT, text=True).strip()
    args.output.mkdir(parents=True, exist_ok=True)
    name = f'{PREFIX}-{revision[:12]}'
    with tempfile.TemporaryDirectory(dir=args.output) as work:
        archive = Path(work) / (name + '.tar.gz')
        subprocess.run(['git', 'archive', '--format=tar.gz', f'--prefix={PREFIX}/', '-o',
                        archive.resolve(), revision], cwd=ROOT, check=True)
        files = inspect(archive)
        digest = hashlib.sha256(archive.read_bytes()).hexdigest()
        manifest = Path(work) / (name + '.json')
        manifest.write_text(json.dumps({'commit': revision, 'archive_sha256': digest,
                                        'files': files}, indent=2, sort_keys=True) + '\n')
        for file in (archive, manifest):
            file.replace(args.output / file.name)
        print(f'{args.output / archive.name} ({len(files)} files)\nSHA-256  {digest}')
        print('Review THIRD_PARTY.md before distribution. This check does not grant permission.')


if __name__ == '__main__':
    main()
