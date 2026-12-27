"""Inspect registry, local service settings and optional offline checks. Never start a task."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

import yaml


ROOT = Path(__file__).resolve().parents[4]
SERVICES = ROOT / "scripts/services"
FILES = dict(camera="cameras", hand="hands", temperature="temperature", voice="voice", video="pico-video")


def fields(value, path=""):
    """Show the shape of a configuration, without logging its values."""
    if isinstance(value, dict):
        for key, item in value.items():
            yield from fields(item, f"{path}.{key}" if path else str(key))
    elif isinstance(value, list):
        if any(isinstance(item, dict) for item in value):
            for item in value:
                yield from fields(item, path + "[]")
        else:
            yield path + "[]"
    else:
        yield path


def inspect_file(path):
    if path.name.removesuffix(".example").endswith(".env"):
        return sorted(set(re.findall(r"^\s*#?\s*(?:export )?([A-Z_][A-Z_0-9]*)=", path.read_text(), re.M)))
    return sorted(set(fields(yaml.safe_load(path.read_text()))))


def command(args, env):
    result = subprocess.run(args, cwd=ROOT, text=True, capture_output=True, env=env, timeout=120)
    if result.returncode:
        raise ValueError(result.stderr.strip() or result.stdout.strip() or f"exit {result.returncode}")
    return result.stdout.strip()


def check_service(name, env):
    group, _, instance = name.partition("/")
    if group not in FILES:
        raise ValueError("Unknown service")
    args = [SERVICES / (group + ".sh")]
    if group in ("camera", "hand"):
        if not re.fullmatch("[A-Za-z_][A-Za-z0-9_]*", instance):
            raise ValueError("Expected service/instance")
        args.append(instance)
    elif instance:
        raise ValueError("Unexpected instance")
    args.append("--check-driver" if group == "hand" else "--check")
    command(args, env)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fields", type=Path, help="List keys in a YAML, JSON or runtime.env file")
    parser.add_argument("--robot", default=os.environ.get("SIM2REAL_ROBOT"))
    parser.add_argument("--hand", default=os.environ.get("SIM2REAL_HAND") or None)
    parser.add_argument("--service", action="append", default=[],
                        help="Repeat for hand/NAME, camera/NAME, video, voice or temperature")
    parser.add_argument("--preflight", choices=("simulator", "robot"))
    args = parser.parse_args()
    if args.fields:
        print("\n".join(inspect_file(args.fields)))
        return 0
    if not args.robot:
        parser.error("Pass --robot ID or set SIM2REAL_ROBOT")
    env = dict(os.environ, SIM2REAL_ROBOT=args.robot)
    query = [sys.executable, ROOT/"scripts/robot.py", "describe", args.robot]
    if args.hand:
        query += ["--hand", args.hand]
        env["SIM2REAL_HAND"] = args.hand
    profile = json.loads(command(query, env))
    report = {key: profile.get(key) for key in (
        "robot", "asset", "hand_id", "hand_asset", "hand_options", "driver", "hand_driver",
        "voice_provider", "temperature_provider", "require_velocity", "require_wbc",
        "reference_config", "retarget_config", "planner_config", "vla_config", "wbc_config",
        "simulation_model", "dataset_export", "raw_recording")}
    report["body_joints"] = len(profile["joints"])
    report["hand_joints"] = {key: len(side["joints"]) for key, side in profile["hand_sides"].items()}
    sys.path.insert(0, str(ROOT))
    from scripts.robot import config_directory, data_config_path
    robot_dir = config_directory(ROOT, args.robot)
    report["config_dir"] = str(robot_dir)
    report["config_files"] = {}
    for name in ("robot.yaml", "reference.yaml", "recorder.yaml", "export.yaml", "services/drivers.json"):
        file = data_config_path(ROOT, args.robot, name) if name in ("recorder.yaml", "export.yaml") else robot_dir / name
        report["config_files"][name] = {"path": str(file), "exists": file.is_file()}
    deployment = robot_dir / "robot.yaml"
    settings = yaml.safe_load(deployment.read_text()) if deployment.is_file() else {}
    if settings and settings.get("robot") != args.robot:
        raise ValueError(f"Unexpected robot in {deployment}")
    for module in ("reference", "wbc", "retarget", "planner", "vla"):
        key = module + "_config"
        if not report[key] and settings.get(key):
            report[key] = str((robot_dir / settings[key]).resolve())
    recorder = data_config_path(ROOT, args.robot, "recorder.yaml")
    if recorder.is_file():
        recording = yaml.safe_load(recorder.read_text())
        if recording.get("robot") != args.robot:
            raise ValueError(f"Unexpected robot in {recorder}")
        report["recording_targets"] = list(recording["targets"])
        report["recording_profiles"] = list(recording["profiles"])
    report["service_files"] = {}
    for key, name in FILES.items():
        file = Path(command(["bash", "-ec",
            'root=$PWD; source scripts/services/config.sh; sim2real_service_config "$1"', "inspect", name], env))
        report["service_files"][key] = {"path": str(file), "exists": file.is_file()}
    report["checks"] = {}
    errors = report["errors"] = {}
    for name in args.service:
        try:
            check_service(name, env)
            report["checks"][name] = "ok"
        except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
            errors[name] = str(exc)
    if args.preflight:
        with tempfile.TemporaryDirectory() as directory:
            try:
                result = command([SERVICES/"workbench.sh", "--state-dir", directory, "--preflight",
                                  "--json", "--target", args.preflight, "--robot", args.robot,
                                  "--hand", profile["hand_id"] or "none"], env)
                report["checks"]["workbench"] = json.loads(result)
                if not report["checks"]["workbench"]["ready"]:
                    errors["workbench"] = "Preflight failed"
            except (ValueError, KeyError, OSError, subprocess.TimeoutExpired) as exc:
                errors["workbench"] = str(exc)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return int(bool(errors))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, subprocess.TimeoutExpired, yaml.YAMLError) as error:
        sys.exit(str(error))
