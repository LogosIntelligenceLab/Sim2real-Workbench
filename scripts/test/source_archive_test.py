"""Regression tests for the public source bundle. No network or working tree writes."""
from pathlib import Path, PurePosixPath
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import source_archive as archive


class SourceArchiveTest(unittest.TestCase):
    def test_local_files(self):
        for name in ('configs/local/g1/runtime.env', 'checkpoints/model.yaml', 'data/raw/capture.json',
                     'src/.env', '.env.production', '.ENV.local', 'scripts/device.env', '.ssh/config', 'id_ed25519',
                     'keys/id_rsa_robot', 'keys/id_ed25519_robot', 'docs/headset.PNG', 'assets/room.jpeg',
                     'tools/.npmrc', 'src/test.P12', 'examples/run.mcap', 'trace.db3', 'model.onnx'):
            with self.subTest(name=name), self.assertRaises(ValueError):
                archive.check_path(PurePosixPath(name))

    def test_package_license(self):
        path = PurePosixPath('src/example/package.xml')
        archive.check_content(path, b'<package><license>Apache-2.0</license><license>MIT</license></package>')
        for tag in ('', '<license/>', '<license>LicenseRef-Pending</license>'):
            with self.subTest(tag=tag), self.assertRaises(ValueError):
                archive.check_content(path, f'<package>{tag}</package>'.encode())

    def test_examples(self):
        for name in ('.env.example', 'scripts/templates/runtime.env.example', 'docs/deployment.md'):
            archive.check_path(PurePosixPath(name))

    def test_misnamed_files(self):
        for raw in (b'\x7fELF', b'!<arch>\n', b'\x89PNG\r\n\x1a\n', b'snapshot\x00bytes',
                    b'version https://git-lfs.github.com/spec/v1\n',
                    b'-----BEGIN ' + b'OPENSSH PRIVATE KEY-----\n'):
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                archive.check_content(PurePosixPath('notes.txt'), raw)

    def test_image_review(self):
        shot = PurePosixPath('docs/assets/workbench.png')
        raw = (archive.ROOT / shot).read_bytes()
        archive.check_content(shot, raw)
        with self.assertRaises(ValueError):
            archive.check_content(shot, raw + b'changed')
        with self.assertRaises(ValueError):
            archive.check_content(PurePosixPath('docs/assets/other.png'), raw)

    def test_camera_mounts(self):
        for name in archive.G1_CAMERA_PARTS:
            path = PurePosixPath(name)
            with self.subTest(name=name):
                archive.check_path(path)
                archive.check_content(path, (archive.ROOT / path).read_bytes())

    def test_mesh(self):
        path = PurePosixPath('src/core/description/models/example/mesh.stl')
        mesh = bytes(80) + (1).to_bytes(4, 'little') + bytes(50)
        archive.check_content(path, mesh)
        with self.assertRaises(ValueError):
            archive.check_content(PurePosixPath('hardware/g1/head_camera/other.stl'), mesh)
        with self.assertRaises(ValueError):
            archive.check_content(path, mesh[:-1])


if __name__ == '__main__':
    unittest.main()
