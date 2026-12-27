"""Fetch pinned public G1 assets. Never replace a mismatched local file."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile

from sonic_models import HASHES, REVISION

ROOT = Path(__file__).resolve().parents[5]
ASSETS = ROOT / 'checkpoints'
SONIC = f'https://huggingface.co/nvidia/GEAR-SONIC/resolve/{REVISION}'
SCALE = 'https://huggingface.co/WeishuaiZeng/ScaleBFM/resolve/233b72d29a42bd7e8ea809dfd7aaf22c4c96b57b'
MIMIC = {
    'policy.onnx': ('1TR5L_eAMzT8OWg4Afes4OpTU8YjS0HyA', 'f647b2674a593cdc9e3b661f653b3f0f120238523a79f3ec7765bc480af22f48'),
    'policy.yaml': ('10A0Wr151QNXLkjQIAoa_C7z-5HUSEhMn', '4cc74220a3aa565baa02a21b725e2de89c7c333d52b06b18b21ddd1f46bb34db'),
    'README.md': ('1YF5du0dBT1qwcH2uVPvgMr-Kr2YtsfsS', '4f69bf740155ea53afffcd17146dc33c591d9213efc269185698261f3351ac69'),
    'SHA256SUMS.txt': ('1dODpVlCK6UDJAZCV35-R2sVKxl9O9GUz', '4e2b87beabdd755c84d1acabf4751c81c3a61a5178abed367b90c32acc940ab6'),
}


def verify(path, digest):
    h = hashlib.sha256()
    with path.open('rb') as data:
        for block in iter(lambda: data.read(1024 * 1024), b''):
            h.update(block)
    if h.hexdigest() != digest:
        raise ValueError(f'SHA256 mismatch: {path}. Check the source and keep custom bundles separate.')


def fetch(path, url, digest):
    if path.exists():
        verify(path, digest)
    else:
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=path.parent) as work:
            tmp = Path(work) / path.name
            subprocess.run(['curl', '-fsSL', '--proto', '=https', '--retry', '3',
                            '--connect-timeout', '20', '--max-time', '600', '-o', str(tmp), url], check=True)
            verify(tmp, digest)
            path.hardlink_to(tmp)
    print('Verified', path, flush=True)


def download_anchor():
    import anchor

    dest = ASSETS / 'anchor-1-release-v0'
    if dest.exists():
        anchor.verify_release(dest)
        subprocess.run(['sha256sum', '--check', '--quiet', 'SHA256SUMS.txt'], cwd=dest, check=True)
        print('Verified', dest, flush=True)
        return

    # The pinned upstream catalog binds the policy archive to its C++ parameters.
    repo = 'https://github.com/ArchonRobotics/anchor'
    revision = '6a0bb0baa58d48ae598df4993d323c11f5a8c5a1'
    with tempfile.TemporaryDirectory(prefix='anchor-') as tmp:
        source = Path(tmp)
        git = ['git', '-C', tmp]
        subprocess.run([*git, 'init', '-q'], check=True)
        subprocess.run([*git, 'fetch', '--depth=1', repo + '.git', revision], check=True)
        subprocess.run([*git, 'checkout', '--quiet', '--detach', revision], check=True)
        catalog = json.loads((source / 'config/resource_downloads.json').read_text())
        release = catalog['release']
        name = 'anchor_1_release_v0_policy.tar.gz'
        url = f"https://huggingface.co/{release['repo_id']}/resolve/{release['revision']}/{name}"
        fetch(source / name, url, release['archives'][name]['sha256'])
        # Only the two graphs and numerical fixture are missing from Git.
        with tarfile.open(source / name, 'r:gz') as archive:
            for file in ('encoder.onnx', 'decoder.onnx', 'numeric_fixture.npz'):
                member = archive.getmember(f'{anchor.RELEASE}/{file}')
                if not member.isfile():
                    raise ValueError(f'Invalid Anchor archive member: {file}')
                with archive.extractfile(member) as data:
                    (source / anchor.RELEASE / file).write_bytes(data.read())
        subprocess.run([sys.executable, anchor.__file__, tmp, '--destination', str(dest),
                        '--source-host', 'github.com', '--source-path', f'{repo}/tree/{revision}',
                        '--source-revision', revision], check=True)


def download(name):
    if name == 'humaniom':
        import humaniom

        dest = ASSETS / humaniom.RELEASE
        base = f'https://huggingface.co/SuLvXiangXin/{humaniom.RELEASE}/resolve/{humaniom.REVISION}'
        for file, digest in humaniom.HASHES.items():
            fetch(dest / file, f'{base}/{file}', digest)
        humaniom.install(dest, dest)
        print('Verified', dest / 'deploy.yaml', flush=True)
    elif name == 'mimiclite':
        for file, (key, digest) in MIMIC.items():
            fetch(ASSETS / 'mimic-lite/v1_1' / file,
                  f'https://drive.usercontent.google.com/download?id={key}&export=download&confirm=t', digest)
    elif name == 'anchor':
        download_anchor()
    elif name == 'sonic':
        root = ASSETS / 'GEAR-SONIC'
        fetch(root / 'LICENSE', f'{SONIC}/LICENSE', '24ab66be50d1aca4fc5e029ef76ce4ceaac6557ea21665caf4b140695a76ffee')
        for file, digest in HASHES['sonic_v1_1'].items():
            fetch(root / 'sonic_v1_1' / file, f'{SONIC}/sonic_v1_1/{file}', digest)
    elif name == 'walk':
        fetch(ASSETS / 'GEAR-SONIC/sample_data/robot.pkl',
              f'{SONIC}/sample_data/robot_filtered/210531/walk_forward_amateur_001__A001.pkl',
              '005aaba3906fa6b99a8b4e89e9d01845d90c5699abf0b5072cc07b099e894f2b')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('assets', nargs='+', choices=('humaniom', 'mimiclite', 'sonic', 'anchor', 'walk'))
    for asset in parser.parse_args().assets:
        try:
            download(asset)
        except (OSError, ValueError, subprocess.CalledProcessError) as error:
            parser.exit(1, f'{asset}: {error}\n')
