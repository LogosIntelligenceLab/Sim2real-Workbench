"""Inspect registry, configuration and optional user unit states. Never start a task."""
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
sys.path.insert(0, str(ROOT))
from scripts.services import inspection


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


def check_service(name, service, env, target, hand):
    group, _, instance = name.partition("/")
    args = [SERVICES / (group + ".sh")]
    if service.flag == "--preflight":
        if not target:
            raise ValueError(f"{group} requires --preflight simulator or robot")
        with tempfile.TemporaryDirectory() as directory:
            result = command(args + ["--state-dir", directory, "--preflight", "--json", "--target", target,
                                     "--robot", env["SIM2REAL_ROBOT"], "--hand", hand or "none"], env)
        return json.loads(result)
    if instance:
        args.append(instance)
    command(args + [service.flag], env)
    return "ok"


def service_coverage(services, robot_dir, profile, files, selected):
    groups = {name.partition("/")[0] for name in selected}
    result = {}
    for group, service in services.items():
        template = bool(service.config and
                        (robot_dir / "services" / f"{service.config}.yaml.example").is_file())
        result[group] = dict(template=template, provider=profile.get(group + "_provider", ""),
                             local=files.get(group, {}).get("exists", False),
                             selected=group in groups, multiple=service.multiple)
    return result


def check_unit(name, service):
    unit = service.unit_name(name)
    output = command(["systemctl", "--user", "show", unit, "-p", "ActiveState", "-p", "SubState",
                      "-p", "UnitFileState", "-p", "NRestarts", "-p", "FragmentPath",
                      "-p", "NeedDaemonReload", "-p", "MainPID"], os.environ)
    state = dict(line.split("=", 1) for line in output.splitlines() if "=" in line)
    inspection.verify_unit(service, name, state)
    return state


def reference_rates(path):
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or "publish_hz" not in config:
        raise ValueError(f"Missing publish_hz in {path}")
    publish = config["publish_hz"]
    retarget = config.get("retarget_hz", 50)
    if type(publish) is not int or publish != 50:
        raise ValueError(f"Reference requires publish_hz: 50 in {path}")
    if type(retarget) not in (int, float) or not 0 < retarget <= 500:
        raise ValueError(f"Invalid retarget_hz in {path}")
    return dict(publish_hz=publish, retarget_hz=retarget)


def main():
    services = inspection.discover(SERVICES)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fields", type=Path, help="List keys in a YAML, JSON or runtime.env file")
    parser.add_argument("--robot", default=os.environ.get("SIM2REAL_ROBOT"))
    parser.add_argument("--hand", default=os.environ.get("SIM2REAL_HAND") or None)
    parser.add_argument("--service", action="append", default=[],
                        help="Repeat for GROUP or GROUP/INSTANCE. Groups: " + ", ".join(services))
    parser.add_argument("--preflight", choices=("simulator", "robot"))
    parser.add_argument("--check-units", action="store_true",
                        help="Also require selected user services to be enabled and active")
    parser.add_argument("--require-coverage", action="store_true",
                        help="Require a selection or exclusion for every registered service group")
    parser.add_argument("--exclude-service", action="append", choices=services, default=[],
                        help="Explicitly exclude an inapplicable group from deployment coverage")
    args = parser.parse_args()
    if args.fields:
        print("\n".join(inspect_file(args.fields)))
        return 0
    if not args.robot:
        parser.error("Pass --robot ID or set SIM2REAL_ROBOT")
    if args.preflight:
        args.service.extend(group for group, service in services.items()
                            if service.flag == "--preflight" and group not in args.service)
    if args.check_units and not args.service:
        parser.error("--check-units requires at least one --service")
    if args.exclude_service and not args.require_coverage:
        parser.error("--exclude-service requires --require-coverage")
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
    errors = report["errors"] = {}
    if report["reference_config"]:
        try:
            report["reference_rates"] = reference_rates(Path(report["reference_config"]))
        except (OSError, ValueError, yaml.YAMLError) as exc:
            errors["reference_rates"] = str(exc)
    recorder = data_config_path(ROOT, args.robot, "recorder.yaml")
    if recorder.is_file():
        recording = yaml.safe_load(recorder.read_text())
        if recording.get("robot") != args.robot:
            raise ValueError(f"Unexpected robot in {recorder}")
        report["recording_targets"] = list(recording["targets"])
        report["recording_profiles"] = list(recording["profiles"])
    report["service_files"] = {}
    for key, service in services.items():
        name = service.config
        if not name:
            continue
        file = Path(command(["bash", "-ec",
            'root=$PWD; source scripts/services/config.sh; sim2real_service_config "$1"', "inspect", name], env))
        report["service_files"][key] = {"path": str(file), "exists": file.is_file()}
    report["service_coverage"] = service_coverage(services, robot_dir, profile, report["service_files"], args.service)
    report["unselected_services"] = sorted(key for key, entry in report["service_coverage"].items()
                                           if not entry["selected"] and key not in args.exclude_service)
    report["checks"] = {}
    if args.check_units:
        report["units"] = {}
    if args.require_coverage:
        report["excluded_services"] = sorted(set(args.exclude_service))
        try:
            inspection.check_coverage(services, report["service_files"], args.service, args.exclude_service)
        except ValueError as exc:
            errors["coverage"] = str(exc)
    for name in dict.fromkeys(args.service):
        try:
            service = inspection.resolve(services, name)
            result = check_service(name, service, env, args.preflight, profile["hand_id"])
            report["checks"][name] = result
            if service.flag == "--preflight" and (not isinstance(result, dict) or result.get("ready") is not True):
                raise ValueError("Preflight failed")
            if args.check_units:
                report["units"][name] = check_unit(name, service)
        except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
            errors[name] = str(exc)
    if args.require_coverage and not errors and args.service:
        report["deployment"] = {
            "modules": list(dict.fromkeys(name.partition("/")[0] for name in args.service)),
            "units": [services[name.partition("/")[0]].unit_name(name) for name in dict.fromkeys(args.service)],
        }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return int(bool(errors))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, subprocess.TimeoutExpired, yaml.YAMLError) as error:
        sys.exit(str(error))
