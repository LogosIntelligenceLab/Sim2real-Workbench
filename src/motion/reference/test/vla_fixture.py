"""WebSocket server test helpers for the VLA client."""
import msgpack
import numpy as np
# The test fixture can run without installing the optional Python worker.
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"python"))
from robot_reference.protocol import JOINT_NAMES


def _encode_array(value):
    # The model server uses byte keys for NumPy fields.
    if isinstance(value, (np.ndarray, np.generic)):
        if value.dtype.kind not in "biuf":
            raise ValueError(f"Unsupported array dtype: {value.dtype}")
        if isinstance(value, np.ndarray):
            return {b"__ndarray__": True, b"data": value.tobytes(),
                    b"dtype": value.dtype.str, b"shape": value.shape}
        return {b"__npgeneric__": True, b"data": value.item(), b"dtype": value.dtype.str}
    raise TypeError(f"Cannot encode {type(value).__name__}")


def _decode_array(value):
    if b"__ndarray__" in value or b"__npgeneric__" in value:
        dtype = np.dtype(value[b"dtype"])
        if dtype.kind not in "biuf":
            raise ValueError(f"Unsupported array dtype: {dtype}")
        if b"__ndarray__" in value:
            return np.ndarray(buffer=value[b"data"], dtype=dtype, shape=value[b"shape"])
        return dtype.type(value[b"data"])
    return value


def pack(value):
    return msgpack.packb(value, default=_encode_array, use_bin_type=True)


def unpack(value):
    return msgpack.unpackb(value, object_hook=_decode_array)
