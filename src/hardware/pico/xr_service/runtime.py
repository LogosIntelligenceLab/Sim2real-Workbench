"""Identify and verify the Sim2Real XR receiver without starting it."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
RUNTIME = ROOT / 'out/xr_service/current'


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def recipe():
    digest = hashlib.sha256()
    for path in sorted(HERE.rglob('*')):
        if not path.is_file() or '__pycache__' in path.parts or path.suffix in ('.pyc', '.md'):
            continue
        digest.update(path.relative_to(HERE).as_posix().encode() + b'\0')
        digest.update(path.read_bytes())
    # ROS messages are generated outside this service's source tree.
    for path in sorted((ROOT / 'src/core/interfaces/msg').glob('*.msg')):
        digest.update(path.relative_to(ROOT).as_posix().encode() + b'\0')
        digest.update(path.read_bytes())
    return digest.hexdigest()


def verify_source(stage=None):
    """Check the pinned files and copy only manifest entries into the build tree."""
    vendor = HERE / 'vendor'
    upstream = json.loads((vendor / 'UPSTREAM.json').read_text())
    checkout = Path(os.environ.get('XR_TOOLKIT_ROOT', ROOT / 'out/deps/XRoboToolkit-PC-Service'))
    if not (checkout / 'RoboticsService').is_dir():
        raise ValueError(f"Set XR_TOOLKIT_ROOT to {upstream['repository']} at {upstream['commit']}")
    for name, expected in upstream['sha256'].items():
        part = Path(name)
        if part.is_absolute() or '..' in part.parts:
            raise ValueError(f'Invalid XR manifest path: {name}')
        source = part.parts[0] == 'RoboticsService'
        data = ((checkout if source else vendor) / part).read_bytes()
        if hashlib.sha256(data).hexdigest() != expected:
            raise ValueError(f'XR source mismatch: {name}. Expected {upstream["commit"]}')
        if stage and source:
            target = stage / part
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)


def binaries():
    arch = {'aarch64': 'aarch64', 'arm64': 'aarch64', 'x86_64': 'x64', 'amd64': 'x64'}[platform.machine()]
    return ['RoboticsServiceProcess', 'lib/libDeviceConnectionManager.so',
            'lib/libCommonUtils.so', 'lib/libBusiness.so', 'lib/libPXREAGRPCServer.so',
            f'SDK/{arch}/libPXREARobotSDK.so', 'SDK/include/PXREARobotSDK.h']


def seal(directory):
    manifest = dict(recipe=recipe(), machine=platform.machine(),
                    sha256={name: sha256(directory / name) for name in binaries()})
    (directory / 'sim2real-build.json').write_text(json.dumps(manifest, indent=2) + '\n')


def verify(directory=RUNTIME, match_source=False):
    manifest = json.loads((directory / 'sim2real-build.json').read_text())
    if manifest['machine'] != platform.machine():
        raise ValueError('XR service build does not match this architecture')
    if match_source and manifest['recipe'] != recipe():
        raise ValueError('XR service build does not match this checkout')
    for name in binaries():
        if sha256(directory / name) != manifest['sha256'].get(name):
            raise ValueError(f'XR service artifact mismatch: {name}')
    return directory.resolve()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['check', 'identity', 'source', 'seal'])
    parser.add_argument('directory', nargs='?', type=Path)
    parser.add_argument('--match-source', action='store_true',
                        help='also require the build to match current sources')
    args = parser.parse_args()
    try:
        if args.action == 'identity':
            print(recipe())
        elif args.action == 'source':
            verify_source(args.directory)
        elif args.action == 'seal':
            if args.directory is None:
                parser.error('seal needs a directory')
            seal(args.directory)
        else:
            print(verify(args.directory or RUNTIME, match_source=args.match_source))
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f'{exc}\nBuild the Sim2Real receiver: bash src/hardware/pico/xr_service/build.sh\n')


if __name__ == '__main__':
    main()
