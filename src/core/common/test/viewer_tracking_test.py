"""The mjviser extension smooths the shared scene offset, not client cameras."""

from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np
from mjviser import ViserMujocoScene

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from robot_common.viewer.smoothed_scene import SmoothedTrackingScene  # noqa: E402


class SceneTrackingTest(unittest.TestCase):
    def test_scene_offset_is_filtered_in_xy_and_fixed_in_z(self):
        scene = object.__new__(SmoothedTrackingScene)
        scene._tracking_time_constant_s = 0.4
        scene.reset_tracking()
        scene.camera_tracking_enabled = True
        scene._tracked_body_id = 1
        passed_offsets = []

        def capture(_self, _body_xpos, _body_xmat, _mocap_pos, _mocap_quat,
                    _env_idx, offset, _mj_data):
            passed_offsets.append(offset.copy())

        dummy = np.empty((0,))
        def update(offset):
            scene._update_visualization_locked(
                dummy, dummy, dummy, dummy, 0, np.asarray(offset, dtype=float), None,
            )

        with patch.object(ViserMujocoScene, "_update_visualization_locked", capture):
            update([0, 0, -1])
            scene._last_tracking_time -= 1 / 30
            update([-1, 0, -1.1])
            np.testing.assert_array_equal(passed_offsets[0], [0, 0, -1])
            self.assertLess(passed_offsets[1][0], 0)
            self.assertGreater(passed_offsets[1][0], -0.2)
            self.assertEqual(passed_offsets[1][2], -1)

            scene.camera_tracking_enabled = False
            update([0, 0, 0])
            np.testing.assert_array_equal(passed_offsets[2], [0, 0, 0])
            self.assertIsNone(scene._filtered_offset)

            scene.camera_tracking_enabled = True
            update([-2, 0, -2])
            np.testing.assert_array_equal(passed_offsets[3], [-2, 0, -2])


if __name__ == "__main__":
    unittest.main()
