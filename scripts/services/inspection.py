"""Read-only checks for registered user services. No start or restart operations."""
from pathlib import Path
import re
from typing import NamedTuple

import yaml


class Service(NamedTuple):
    unit: Path
    flag: str
    config: str

    @property
    def multiple(self):
        return self.unit.name.endswith("@.service")

    def unit_name(self, name):
        instance = name.partition("/")[2]
        return self.unit.name.replace("@.", f"@{instance}.")


def discover(directory):
    services = {}
    for unit in sorted((directory / "systemd").glob("sim2real-*.service")):
        match = re.fullmatch(r"sim2real-([a-z][a-z0-9_-]*)@?\.service", unit.name)
        if not match or match[1] in services:
            raise ValueError(f"Invalid or duplicate service definition: {unit}")
        group = match[1]
        definition = directory / "checks" / (group + ".conf")
        parts = definition.read_text().split()
        if (len(parts) not in (1, 2) or parts[0] not in ("--check", "--check-driver", "--preflight")
                or (len(parts) == 2 and not re.fullmatch(r"[a-z][a-z0-9_-]*", parts[1]))):
            raise ValueError(f"Invalid inspection definition: {definition}")
        service = Service(unit, parts[0], parts[1] if len(parts) == 2 else "")
        if service.multiple and (not service.config or service.flag == "--preflight"):
            raise ValueError(f"Expected an instance configuration in {definition}")
        if not (directory / (group + ".sh")).is_file():
            raise ValueError(f"Missing launcher for {group}")
        services[group] = service
    if not services:
        raise ValueError(f"No service definitions under {directory}")
    missing = {p.stem for p in (directory / "checks").glob("*.conf")} - set(services)
    if missing:
        raise ValueError("Missing unit definitions: " + ", ".join(sorted(missing)))
    return services


def resolve(services, name):
    group, separator, instance = name.partition("/")
    if group not in services:
        raise ValueError(f"Unknown service: {group}")
    service = services[group]
    if service.multiple:
        if not re.fullmatch("[A-Za-z_][A-Za-z0-9_]*", instance):
            raise ValueError(f"Expected {group}/INSTANCE")
    elif separator:
        raise ValueError(f"Unexpected instance: {name}")
    return service


def instance_names(group, path):
    # Read only the top-level IDs. Launchers validate device-specific fields.
    node = yaml.compose(path.read_text(), Loader=yaml.SafeLoader)
    if not isinstance(node, yaml.MappingNode) or not node.value:
        raise ValueError(f"Expected a nonempty instance mapping in {path}")
    names = set()
    for key, _ in node.value:
        if (key.tag != "tag:yaml.org,2002:str" or not re.fullmatch("[A-Za-z_][A-Za-z0-9_]*", key.value)
                or key.value in names):
            raise ValueError(f"Invalid or duplicate instance at {path}:{key.start_mark.line + 1}")
        names.add(key.value)
    return {f"{group}/{name}" for name in names}


def check_coverage(services, files, selected, excluded):
    groups = {name.partition("/")[0] for name in selected}
    conflict = groups.intersection(excluded)
    if conflict:
        raise ValueError("Selected and excluded: " + ", ".join(sorted(conflict)))
    missing = set(services).difference(groups, excluded)
    unexpected = set()
    errors = []
    for group in sorted(groups.intersection(services)):
        if not services[group].multiple:
            continue
        try:
            expected = instance_names(group, Path(files[group]["path"]))
        except (ValueError, OSError, yaml.YAMLError) as exc:
            errors.append(f"{group}: {exc}")
            continue
        listed = {name for name in selected if name.partition("/")[0] == group}
        missing.update(expected - listed)
        unexpected.update(listed - expected)
    if missing:
        errors.append("Missing selections: " + ", ".join(sorted(missing)))
    if unexpected:
        errors.append("Unknown instances: " + ", ".join(sorted(unexpected)))
    if errors:
        raise ValueError(". ".join(errors))


def verify_unit(service, name, state):
    unit = service.unit_name(name)
    if (state.get("ActiveState") != "active" or state.get("SubState") != "running"
            or state.get("UnitFileState") != "enabled" or state.get("NeedDaemonReload") != "no"):
        raise ValueError(f"{unit}: {state}")
    fragment = Path(state.get("FragmentPath", ""))
    if not fragment.is_absolute() or fragment.resolve(strict=True) != service.unit.resolve(strict=True):
        raise ValueError(f"{unit}: unexpected unit definition {fragment}")
    group = name.partition("/")[0]
    launcher = Path.home() / ".local/libexec/sim2real" / group
    expected = service.unit.parents[1] / (group + ".sh")
    if launcher.resolve() != expected.resolve(strict=True):
        raise ValueError(f"{unit}: unexpected launcher {launcher.resolve()}")
