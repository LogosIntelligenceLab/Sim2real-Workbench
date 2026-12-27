"""Canonical physical pose boundary shared by local Python model adapters."""
import numpy as np
from robot_description.motion_contracts import RPD_G1_JOINT_NAMES as JOINT_NAMES


def poses(value, joint_names=JOINT_NAMES):
    result = np.array(value, dtype=np.float32, copy=True)
    if result.ndim != 2 or result.shape[1] != 7 + len(joint_names) or not len(result) or not np.isfinite(result).all():
        raise ValueError(f'Expected finite world poses with {len(joint_names)} joint positions')
    norms = np.linalg.norm(result[:, 3:7].astype(np.float64), axis=1)
    if np.any(norms < 1e-8):
        raise ValueError('World pose contains a zero quaternion')
    result[:, 3:7] /= norms[:, None]
    for index in range(1, len(result)):
        if np.dot(result[index-1, 3:7], result[index, 3:7]) < 0:
            result[index, 3:7] *= -1
    return result
