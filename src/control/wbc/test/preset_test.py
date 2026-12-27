"""Offline checks for the public G1 presets. No model download or robot access."""
import hashlib
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[4]

with patch.object(sys, 'path', [str(ROOT / 'src/control/wbc/scripts/import'), *sys.path]):
    import humaniom
    import public_models
    import velocity


class Presets(unittest.TestCase):
    def test_velocity_import_requires_a_matched_pair(self):
        def pins(version):
            return {name: hashlib.sha256((name + version).encode()).hexdigest()
                    for name in ('policy.yaml', 'policy.onnx')}

        with tempfile.TemporaryDirectory() as tmp, patch.object(velocity, 'HASHES', pins('public')), \
                patch.object(velocity, 'ORIGINAL_HASHES', pins('original')):
            source = Path(tmp)
            for version in ('public', 'original'):
                for name in pins(version):
                    (source / name).write_text(name + version)
                dest = source / version
                velocity.install(source, dest)
                expected = {f'{digest}  {name}' for name, digest in pins(version).items()}
                self.assertEqual(set((dest / 'SHA256SUMS').read_text().splitlines()), expected)
            (source / 'policy.yaml').write_text('policy.yamlpublic')
            with self.assertRaisesRegex(ValueError, 'SHA-256'):
                velocity.install(source, source / 'mixed')
            self.assertFalse((source / 'mixed').exists())

    def test_download_requires_hash_and_preserves_existing_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'model.onnx'
            expected = hashlib.sha256(b'model').hexdigest()
            def write_download(argv, check):
                Path(argv[argv.index('-o') + 1]).write_bytes(b'model')

            with patch.object(public_models.subprocess, 'run', side_effect=write_download) as curl:
                with self.assertRaisesRegex(ValueError, 'SHA256'):
                    public_models.fetch(path, 'https://example.invalid', 'bad')
                self.assertFalse(path.exists())
                public_models.fetch(path, 'https://example.invalid', expected)
                public_models.fetch(path, 'https://example.invalid', expected)
                path.write_bytes(b'custom')
                with self.assertRaisesRegex(ValueError, 'SHA256'):
                    public_models.fetch(path, 'https://example.invalid', expected)
                self.assertEqual(path.read_bytes(), b'custom')
                self.assertEqual(curl.call_count, 2)


    def test_public_humaniom_prepares_deployment(self):
        pair = {'policy.yaml': b'usage: test\n', 'policy.onnx': b'fixture'}
        pins = {name: hashlib.sha256(data).hexdigest() for name, data in pair.items()}

        def download(argv, check):
            path = Path(argv[argv.index('-o') + 1])
            self.assertEqual(argv[-1], f'https://huggingface.co/SuLvXiangXin/{humaniom.RELEASE}'
                             f'/resolve/{humaniom.REVISION}/{path.name}')
            path.write_bytes(pair[path.name])

        with tempfile.TemporaryDirectory() as tmp, patch.object(public_models, 'ASSETS', Path(tmp)), \
                patch.object(humaniom, 'HASHES', pins), \
                patch.object(public_models.subprocess, 'run', side_effect=download) as curl:
            dest = Path(tmp) / humaniom.RELEASE
            public_models.download('humaniom')
            self.assertTrue((dest / 'kinematics.yaml').is_file())
            (dest / 'deploy.yaml').unlink()
            public_models.download('humaniom')
            self.assertEqual(curl.call_count, 2)
            self.assertEqual(yaml.safe_load((dest / 'deploy.yaml').read_text())['model_path'], 'policy.onnx')
            (dest / 'policy.yaml').write_bytes(b'custom')
            with self.assertRaisesRegex(ValueError, 'SHA256'):
                public_models.download('humaniom')
            self.assertEqual((dest / 'policy.yaml').read_bytes(), b'custom')

    def test_humaniom_import(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp)
            dest = source / humaniom.RELEASE
            pair = {'policy.yaml': b'usage: test\n', 'policy.onnx': b'fixture'}
            for name, data in pair.items():
                (source / name).write_bytes(data)
            with self.assertRaisesRegex(ValueError, 'SHA256'):
                humaniom.install(source, dest)
            self.assertFalse(dest.exists())
            pins = {name: hashlib.sha256(data).hexdigest() for name, data in pair.items()}
            with patch.object(humaniom, 'HASHES', pins):
                humaniom.install(source, dest)
                humaniom.install(dest, dest)
                for name, data in pair.items():
                    self.assertEqual((dest / name).read_bytes(), data)
                entry = yaml.safe_load((dest / 'deploy.yaml').read_text())
                self.assertEqual(entry['usage'], 'test')
                fk = yaml.safe_load((dest / entry['deployment']['kinematics']).read_text())
                self.assertEqual(fk['root'], 'pelvis')
                self.assertEqual(len({link['joint'] for link in fk['links'] if 'joint' in link}), 29)
                manifest = (dest / 'SHA256SUMS.txt').read_text().splitlines()
                self.assertEqual({line.split()[1] for line in manifest},
                                 {*pair, 'deploy.yaml', 'kinematics.yaml'})
                for line in manifest:
                    digest, name = line.split()
                    public_models.verify(dest / name, digest)
                (dest / 'deploy.yaml').write_text('custom')
                with self.assertRaisesRegex(ValueError, 'Unexpected contents'):
                    humaniom.install(source, dest)
                self.assertEqual((dest / 'deploy.yaml').read_text(), 'custom')

    def test_native_profiles(self):
        for name, (policy, backend, model) in {
            'humaniom': ('humaniom', 'humaniom', humaniom.RELEASE + '/deploy.yaml'),
            'mimiclite_v1_1': ('mimiclite', 'mimiclite', 'mimic-lite/v1_1/policy.yaml'),
            'sonic_v1_1': ('sonic', 'sonic', 'sonic-v1-1-g1/policy.yaml'),
            'scalebfm': ('scalebfm', 'scalebfm', 'scalebfm-xl-22200/policy.yaml'),
            'anchor_1': ('anchor', 'anchor', 'anchor-1-release-v0/policy.yaml'),
        }.items():
            path = ROOT / 'configs/robots/g1/wbc' / (name + '.yaml')
            cfg = yaml.safe_load(path.read_text())
            self.assertEqual((cfg['robot'], cfg['rl_rate']), ('g1', 50))
            self.assertEqual(cfg['flow']['initial_state'], 'passive')
            self.assertEqual(cfg['flow']['reference_policy'], policy)
            tracking = cfg['policies'][policy]
            self.assertEqual((tracking['backend'], tracking['role'], tracking['motion_backend']),
                             (backend, 'tracking', 'ros'))
            self.assertEqual(tracking.get('reference_kind', 'robot'), 'robot')
            for key, entry in [(policy, model), ('velocity', 'velocity/policy.yaml')]:
                self.assertEqual((path.parent / cfg['policies'][key]['policy_config']).resolve(),
                                 (ROOT / 'checkpoints' / entry).resolve())


if __name__ == '__main__':
    unittest.main()
