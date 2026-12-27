"""Reducing neutral hand bones must preserve the old rendered mesh geometry."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
from robot_common.viewer.smpl import rigid_hand_weights


class NeutralHandSkinTest(unittest.TestCase):
    def test_neutral_hands_deform_identically_after_merging_bones(self):
        rng = np.random.default_rng(42)
        vertices = rng.normal(size=(200, 3))
        rest = rng.normal(size=(52, 3))
        weights = rng.random((len(vertices), 52)).astype(np.float32)
        weights /= weights.sum(axis=1, keepdims=True)

        def skin(weights, rotations, positions):
            indices = np.argsort(weights, axis=1)[:, -4:]
            result = np.zeros_like(vertices)
            for column in range(4):
                bones = indices[:, column]
                transformed = np.einsum('vij,vj->vi', rotations[bones], vertices-rest[bones]) + positions[bones]
                result += weights[np.arange(len(vertices)), bones, None] * transformed
            return result

        for _ in range(3):
            rotations = np.linalg.qr(rng.normal(size=(52, 3, 3)))[0]
            positions = rng.normal(size=(52, 3))
            for wrist, fingers in [(20, slice(22, 37)), (21, slice(37, 52))]:
                rotations[fingers] = rotations[wrist]
                positions[fingers] = positions[wrist] + (rest[fingers]-rest[wrist]) @ rotations[wrist].T
            original = skin(weights, rotations, positions)
            reduced = skin(rigid_hand_weights(weights), rotations[:22], positions[:22])
            np.testing.assert_allclose(reduced, original, rtol=1e-6, atol=1e-7)


if __name__ == '__main__':
    unittest.main()
