#!/usr/bin/env python3
"""Query the installed robot registry and live service data without opening a device."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
# Identity of legacy profiles that predate an explicit robot field.
LEGACY_ROBOT = "g1"


def package_prefix(package):
    # Use the same first registered package as ament_index_cpp. An overlay
    # without an executable must never silently run the older provider.
    search = os.environ.get("AMENT_PREFIX_PATH", "")
    for directory in search.split(os.pathsep):
        if directory and (Path(directory) / "share/ament_index/resource_index/packages" / package).is_file():
            return Path(directory)
    if not search:
        return Path(os.environ.get("SIM2REAL_INSTALL_ROOT") or ROOT / "install") / package
    return None


def query(robot=None, hand=None):
    if hand is not None and (not isinstance(hand, str) or not re.fullmatch(r"[a-z][a-z0-9_]{0,63}", hand)):
        raise ValueError("Invalid hand ID")
    if robot is not None and not re.fullmatch(r"[a-z][a-z0-9_]{0,63}", robot):
        raise ValueError("Invalid robot ID")
    prefix = package_prefix("robot_description")
    if prefix and os.environ.get("AMENT_PREFIX_PATH"):
        executable = prefix / "lib/robot_description/robot_profile"
        args = ["list"] if robot is None else ["describe", robot]
        if hand is not None:
            args.extend(["--hand", hand])
        result = subprocess.run([executable, *args], capture_output=True, text=True)
        if result.returncode:
            raise ValueError(result.stderr.strip() or "Robot profile lookup failed")
        value = json.loads(result.stdout)
    else:
        # Source-only runtime dry runs are also used before the first install.
        base = ROOT / "src/core/description"
        if robot is None:
            return sorted(p.stem for p in (base / "profiles").glob("*.json"))
        bundled = base / "profiles" / (robot + ".json")
        if not bundled.is_file():
            raise ValueError(f"Unknown robot {robot}. Source .env and the robot package's local_setup.bash.")
        value = json.loads(bundled.read_text())
        value["startup_driver"] = value.get("driver", "")
        hands = {}
        for path in sorted((base / "profiles/hands").glob("*.json")):
            addon = json.loads(path.read_text())
            if addon["robot"] == robot and addon["body_asset"] == value["asset"]:
                if "device" in addon:
                    device = base / "profiles/devices" / (addon["device"] + ".json")
                    addon.update(json.loads(device.read_text()))
                hands[addon["id"]] = addon
        value["hand_options"] = {k: v["label"] for k, v in hands.items()}
        value["hand_sides"] = {}
        default = next((k for k, v in hands.items() if v.get("legacy_default")), "none")
        chosen = hand if hand is not None else default
        if chosen != "none":
            if chosen not in hands:
                raise ValueError(f"Unknown hand assembly {robot}_{chosen}")
            addon = hands[chosen]
            if "mounts" in addon:
                # Generated scenes only exist after installing robot_description.
                addon.pop("simulation_model", None)
            if not addon.get("legacy_default"):
                value.update(raw_recording=False, vla=False)
            value["hand_sides"] = {k: addon[k] for k in ("left", "right") if k in addon}
            for key in ("id", "label", "asset", "driver"):
                value["hand_" + key] = addon.get(key, "")
            for key in ("simulation_model", "scene_model", "hand_model", "hand_mapping"):
                value[key] = addon.get(key, "")
        for key in ("simulation_model", "scene_model", "ik_model", "hand_model", "hand_mapping"):
            value[key] = str(base / value[key]) if value.get(key) else ""
        value["hand_assembly"] = bool(value.get("hand_id"))
        for key in ("hand_id", "hand_label", "hand_asset", "hand_driver", "voice_provider", "reference_config",
                    "retarget_config", "planner_config", "vla_config", "wbc_config"):
            value.setdefault(key, "")
    if robot is not None:
        value.setdefault("temperature_provider", "")
        value.setdefault("require_velocity", False)
    return value


def config_directory(root, robot):
    """Use the deployment directory or the registered package's complete configuration."""
    if not re.fullmatch(r"[a-z][a-z0-9_]{0,63}", robot):
        raise ValueError("Invalid robot ID")
    directory = Path(root) / "configs/robots" / robot
    if not directory.is_dir():
        for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
            marker = Path(prefix) / "share/ament_index/resource_index/robot_bodies" / robot
            if prefix and marker.is_file():
                package = marker.read_text().strip()
                if not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_-]*", package):
                    raise ValueError("Invalid robot package")
                return Path(prefix) / "share" / package / "configs"
    return directory


def data_config_path(root, robot, filename):
    """Resolve a whole recording or export profile, matching Workbench discovery."""
    if filename not in ("recorder.yaml", "export.yaml"):
        raise ValueError("Invalid data config filename")
    default = config_directory(root, robot) / filename
    local = Path(root) / "configs/local" / robot / filename
    return local if local.exists() or local.is_symlink() else default


def default_wbc_config(profile):
    if profile["wbc_config"]:
        return profile["wbc_config"]
    path = config_directory(ROOT, profile["robot"]) / "robot.yaml"
    if not path.is_file():
        return ""
    import yaml
    settings = yaml.safe_load(path.read_text())
    if settings.get("robot") != profile["robot"]:
        raise ValueError("Deployment and robot disagree")
    name = settings.get("wbc_config")
    if not name:
        return ""
    if not isinstance(name, str) or Path(name).suffix not in (".yaml", ".yml"):
        raise ValueError("Invalid default WBC path")
    return str((path.parent / name).resolve())


def read_temperature(robot):
    runtime = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}")
    path = runtime / "sim2real-temperature.json"
    try:
        data = json.loads(path.read_text())
    except FileNotFoundError:
        raise ValueError(f"No live temperature data for {robot}") from None
    if not isinstance(data, dict) or data.get("robot") != robot or data.get("schema_version") not in (1, 2):
        raise ValueError(f"No matching temperature snapshot for {robot}")
    now = time.monotonic()
    if not fresh(data, now):
        raise ValueError("Stale or invalid temperature timestamp")
    if data["schema_version"] == 1:
        validate_sample(data)
        return data
    sources = data.get("sources")
    if not isinstance(sources, dict) or not sources:
        raise ValueError("Missing temperature sources")
    for name, sample in sources.items():
        if not isinstance(sample, dict) or sample.get("state") not in (
                "online", "starting", "unsupported", "unavailable", "failed"):
            raise ValueError(f"Invalid temperature source {name}")
        if sample["state"] == "online" and fresh(sample, now):
            validate_sample(sample)
        else:
            if sample["state"] == "online":
                sample["state"] = "expired"
            sample.pop("components", None)
    return data


def fresh(data, now):
    start = data.get("received_monotonic_s")
    end = data.get("valid_until_monotonic_s")
    return all(type(t) in (float, int) and math.isfinite(t) for t in (start, end)) and start <= now <= end


def validate_sample(data):
    if type(data.get("sequence")) is not int or data["sequence"] < 0:
        raise ValueError("Invalid temperature sequence")
    components = data.get("components")
    if not isinstance(components, list) or not components:
        raise ValueError("Empty temperature snapshot")
    seen = set()
    for item in components:
        if not isinstance(item, dict):
            raise ValueError("Invalid temperature component")
        name, values = item.get("id"), item.get("celsius")
        if (not isinstance(name, str) or not name or name in seen or
                not isinstance(item.get("alarm"), bool) or not isinstance(values, list) or
                not values or not all(type(v) in (float, int) and math.isfinite(v) for v in values)):
            raise ValueError("Invalid temperature component")
        seen.add(name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("list")
    temperature = sub.add_parser("temperature", help="Read the latest local temperature snapshot")
    temperature.add_argument("robot")
    describe = sub.add_parser("describe")
    describe.add_argument("robot")
    describe.add_argument("--hand", help="Installed hand ID or none")
    fields = describe.add_mutually_exclusive_group()
    fields.add_argument("--field")
    fields.add_argument("--fields", nargs="+", help="Return one value per line, including empty fields")
    args = parser.parse_args()
    try:
        if args.command == "temperature":
            snapshot = read_temperature(args.robot)
            print(json.dumps(snapshot, ensure_ascii=False, indent=2))
            if "sources" in snapshot and not any(s["state"] == "online" for s in snapshot["sources"].values()):
                parser.exit(2, "No live temperature sources\n")
            return
        value = query(getattr(args, "robot", None), getattr(args, "hand", None))
        if getattr(args, "fields", None) or getattr(args, "field", None):
            value["config_dir"] = str(config_directory(ROOT, args.robot))
            lines = []
            for key in args.fields or [args.field]:
                item = default_wbc_config(value) if key == "default_wbc_config" else value[key]
                line = item if isinstance(item, str) else json.dumps(item)
                if any(char in line for char in "\r\n\0"):
                    raise ValueError(f"Invalid line break or NUL in {key}")
                lines.append(line)
            print("\n".join(lines))
        else:
            print(json.dumps(value, ensure_ascii=False, indent=2))
    except (KeyError, ValueError, OSError) as exc:
        parser.exit(2, f"{exc}\n")


if __name__ == "__main__":
    main()
