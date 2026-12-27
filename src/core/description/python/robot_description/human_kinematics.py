"""Pure NumPy human hand FK shared by retargeting and offline visualization."""
from pathlib import Path
import numpy as np
from robot_common.rotations import human_rotation_matrix

HAND_PARENTS = (-1, 0, 1, -1, 3, 4, -1, 6, 7, -1, 9, 10, -1, 12, 13)


class HumanHandKinematics:
  # Same neutral mesh landmarks used to calibrate and verify TriggerHands.
  _tips = {"left": (2746, 2319, 2445, 2556, 2673),
    "right": (6191, 5782, 5905, 6016, 6133)}
  _terminal = np.array((14, 2, 5, 11, 8))  # thumb, index, middle, ring, pinky

  def __init__(self, model_path: str | Path) -> None:
    with np.load(model_path, allow_pickle=True) as model:
      vertices = np.asarray(model["v_template"], dtype=np.float64)
      joints = np.asarray(model["J_regressor"], dtype=np.float64) @ vertices
      parents = np.asarray(model["kintree_table"])[0]
    if joints.shape != (52, 3) or not np.isfinite(joints).all():
      raise ValueError("hand retarget requires the neutral 52-joint SMPL-H template")
    self.offsets = {}
    self.tip_offsets = {}
    self.thumb_bases = {}
    for side, start, wrist in (("left", 22, 20), ("right", 37, 21)):
      expected = np.array([wrist if parent < 0 else start + parent for parent in HAND_PARENTS])
      if not np.array_equal(parents[start:start + 15], expected):
        raise ValueError("SMPL-H hand parents do not match canonical SMPL-H")
      self.offsets[side] = joints[start:start + 15] - joints[expected]
      self.thumb_bases[side] = self.offsets[side][12].copy()
      self.tip_offsets[side] = vertices[list(self._tips[side])] - joints[start + self._terminal]

  def joint_transforms(self, pose: np.ndarray, side: str):
    if side not in self.offsets:
      raise ValueError("hand side must be left or right")
    local = human_rotation_matrix(np.asarray(pose).reshape(15, 6), (15, 6)).astype(np.float32)
    if local.shape != (15, 3, 3):
      raise ValueError("human hand pose must contain 15 local rotations")
    rotations = np.empty_like(local)
    positions = np.empty((15, 3))
    for joint, parent in enumerate(HAND_PARENTS):
      parent_rotation = np.eye(3) if parent < 0 else rotations[parent]
      parent_position = np.zeros(3) if parent < 0 else positions[parent]
      positions[joint] = parent_position + parent_rotation @ self.offsets[side][joint]
      rotations[joint] = parent_rotation @ local[joint]
    return positions, rotations

  def forward(self, pose: np.ndarray, side: str) -> np.ndarray:
    positions, rotations = self.joint_transforms(pose, side)
    return positions[self._terminal] + np.einsum("nij,nj->ni",
      rotations[self._terminal], self.tip_offsets[side])
