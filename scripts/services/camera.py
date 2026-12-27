"""Launch one configured camera through the installed ROS bridge."""
import argparse
import os
from pathlib import Path
import re
import sys

import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = Path(os.environ["SIM2REAL_CAMERA_CONFIG"])
FIELDS = {"device", "driver", "driver_options", "driver_config", "frame_id", "width", "height", "fps"}


class CameraConfig(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        mapping = super().construct_mapping(node, deep=deep)
        if len(mapping) != len(node.value):
            raise ValueError(f"Duplicate key in camera configuration at line {node.start_mark.line + 1}")
        return mapping


def setting(value):
    """Resolve a single runtime.env reference, without shell evaluation."""
    if not isinstance(value, str):
        raise ValueError("Camera settings must be strings")
    match = re.fullmatch(r"\$\{([A-Z_][A-Z0-9_]*)(?::-([^}]*))?\}", value)
    if match:
        return os.getenv(match[1]) or match[2] or ""
    return value


def camera_arguments(cameras, name):
    if not isinstance(cameras, dict) or not isinstance(cameras.get(name), dict):
        raise ValueError(f"Unknown camera {name}")
    spec = cameras[name]
    if not re.fullmatch("[a-zA-Z_][a-zA-Z0-9_]*", name) or set(spec) - FIELDS:
        raise ValueError(f"Invalid camera ID or fields for {name}: {set(spec) - FIELDS}")
    driver = spec.get("driver")
    if not isinstance(driver, str) or not re.fullmatch("[a-z][a-z0-9_]*", driver):
        raise ValueError("Expected an installed driver ID")
    args = ["--driver", driver, "--camera", name]
    device = setting(spec.get("device", ""))
    if device:
        if device.startswith("/"):
            path = Path(device).resolve(strict=True)
            for other, entry in cameras.items():
                if name != other and isinstance(entry, dict):
                    candidate = setting(entry.get("device", ""))
                    if candidate.startswith("/") and path == Path(candidate).resolve():
                        raise ValueError(f"{name} and {other} must use different devices")
        args += ["--device", device]
    for key in ("width", "height", "fps"):
        if type(spec.get(key)) is not int or spec[key] <= 0:
            raise ValueError(f"{key} must be a positive integer")
        args += ["--" + key, str(spec[key])]
    for key in ("frame_id", "driver_config"):
        if key not in spec:
            continue
        value = spec[key]
        if not isinstance(value, str) or not value:
            raise ValueError(f"Empty or invalid {key}")
        if key != "frame_id":
            path = (CONFIG.parent / Path(value).expanduser()).resolve(strict=True)
            if not path.is_file():
                raise ValueError(f"Invalid {key}: {path}")
            value = str(path)
        args += ["--" + key.replace("_", "-"), value]
    options = spec.get("driver_options", {})
    if isinstance(options, str):
        path = (CONFIG.parent / Path(options).expanduser()).resolve(strict=True)
        options = yaml.load(path.read_text(), Loader=CameraConfig)
    if not isinstance(options, dict):
        raise ValueError("Expected a driver_options mapping")
    for key, value in options.items():
        if not isinstance(key, str) or not re.fullmatch("[a-zA-Z_][a-zA-Z0-9_]*", key):
            raise ValueError(f"Invalid driver option name: {key}")
        resolved = setting(value)
        if not resolved:
            raise ValueError(f"Missing driver option: {key}")
        args += ["--option", f"{key}={resolved}"]
    return args


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("camera")
    parser.add_argument("--check", action="store_true", help="Resolve device and driver without streaming")
    args = parser.parse_args()
    try:
        node = Path(os.getenv("SIM2REAL_INSTALL_ROOT") or ROOT / "install") / "robot_camera/lib/robot_camera/camera_node"
        options = camera_arguments(yaml.load(CONFIG.read_text(), Loader=CameraConfig), args.camera)
        if args.check:
            options.append("--check-driver")
        os.execv(node, [str(node), *options])
    except (OSError, ValueError, yaml.YAMLError) as error:
        sys.exit(f"Camera {args.camera} ({CONFIG}): {error}")


if __name__ == "__main__":
    main()
