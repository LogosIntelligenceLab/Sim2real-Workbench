"""Pure NumPy WXYZ quaternion and 6D rotation operations."""
import numpy as np


def quat_conj(q: np.ndarray) -> np.ndarray:
  return np.array([q[0], -q[1], -q[2], -q[3]], dtype=np.float32)

def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
  w1, x1, y1, z1 = a
  w2, x2, y2, z2 = b
  return np.array([
    w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
    w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
    w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
  ], dtype=np.float32)

def quat_rotate(q: np.ndarray, vector: np.ndarray) -> np.ndarray:
  pure = np.array([0, vector[0], vector[1], vector[2]], dtype=np.float32)
  return quat_mul(quat_mul(q, pure), quat_conj(q))[1:]


def human_rotation_matrix(value, shape):
    """SMPL-H hand poses store complete rotation columns, in Y-up."""
    value = np.asarray(value, dtype=np.float64)
    if value.shape != shape or not np.isfinite(value).all():
        raise ValueError(f"Expected finite hand rotation {shape}")
    a, b = value[..., :3], value[..., 3:]
    na, nb = np.linalg.norm(a, axis=-1, keepdims=True), np.linalg.norm(b, axis=-1, keepdims=True)
    if np.any(na <= 1e-8) or np.any(nb <= 1e-8):
        raise ValueError("Zero hand rotation")
    a, b = a / na, b / nb
    b -= np.sum(a*b, axis=-1, keepdims=True)*a
    norm = np.linalg.norm(b, axis=-1, keepdims=True)
    if np.any(norm <= 1e-6):
        raise ValueError("Collinear hand rotation")
    b /= norm
    return np.stack((a, b, np.cross(a, b)), axis=-1)
