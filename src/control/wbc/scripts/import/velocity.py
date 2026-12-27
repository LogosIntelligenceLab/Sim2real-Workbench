"""Install and verify the pinned G1 velocity bundle from a local directory."""
import argparse
import hashlib
from pathlib import Path
import shutil
import tempfile


DESTINATION = Path(__file__).resolve().parents[5] / 'checkpoints/velocity'
HASHES = {
    'policy.yaml': '22635fc0426cdeeb8a382c733cc23bbefa71fc7f2dde302464234ec5316d06b5',
    'policy.onnx': '904ffd7268a95c6188ee2b615207b8ae75d5c6129b43217376360eeb1299dd7c',
}
ORIGINAL_HASHES = {
    'policy.yaml': '01543d30479a217752af02ee5c37c0912f5c0c5b5fc24374a91fff6ef6a1f96f',
    'policy.onnx': '2a66ca6336eadb3c0b34b557763f3e06d01ff8fcf6260dd4cedbd69d6093fc28',
}


def verify(directory):
    hashes = {name: hashlib.sha256((directory / name).read_bytes()).hexdigest() for name in HASHES}
    if hashes not in (HASHES, ORIGINAL_HASHES):
        raise ValueError(f'Unexpected SHA-256 pair in {directory}. Keep matching releases together.')
    return hashes


def install(source, destination=DESTINATION):
    if destination.exists():
        verify(destination)
        if not (destination / 'SHA256SUMS').is_file():
            raise ValueError(f'Missing {destination}/SHA256SUMS. Preserve and inspect the existing bundle.')
        return
    verify(source)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        bundle = Path(tmp) / 'velocity'
        bundle.mkdir()
        for filename in HASHES:
            shutil.copyfile(source / filename, bundle / filename)
        hashes = verify(bundle)
        (bundle / 'SHA256SUMS').write_text(''.join(f'{digest}  {path}\n' for path, digest in hashes.items()))
        (bundle / 'SOURCE').write_text('Operator-supplied G1 Velocity v1, verified by velocity.py\n')
        bundle.rename(destination)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='Directory containing policy.yaml and policy.onnx')
    args = parser.parse_args()
    try:
        install(args.source)
        print(f'Verified {DESTINATION}')
    except (ValueError, OSError) as error:
        parser.exit(1, f'{error}\n')
