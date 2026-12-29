#!/usr/bin/env bash
# Initialize service settings and opt-in data profiles. Never replace local settings.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/scripts/services/config.sh"
if [[ ${1:-} == --robot ]]; then
  [[ ${2:-} =~ ^[a-z][a-z0-9_]{0,63}$ ]] || { echo "Invalid robot ID" >&2; exit 2; }
  export SIM2REAL_ROBOT="$2"
  shift 2
fi
groups="$(sim2real_config_groups)"
mapfile -t configurable <<< "$groups"
if (( $# == 0 )); then set -- "${configurable[@]}"; fi
declare -A selected=()
for module in "$@"; do
  if [[ "$module" != runtime && "$module" != recorder && "$module" != export ]] &&
      ! grep -Fxq -- "$module" <<< "$groups"; then
    echo "Usage: $0 [--robot ID] [runtime ${configurable[*]} recorder export ...]" >&2
    exit 2
  fi
  selected[$module]=1
done

copy_missing() {
  local template="$1" destination="$2"
  if [[ -e "$destination" || -L "$destination" ]]; then
    echo "Keeping $destination"
    return
  fi
  mkdir -p "$(dirname "$destination")"
  cp -n -- "$template" "$destination"
  echo "Created $destination"
}

copy_missing "$root/.env.example" "$root/.env"
copy_missing "$root/scripts/templates/runtime.env.example" "$root/configs/local/runtime.env"
# The selected NIC need not exist yet during installation.
SIM2REAL_INSTANCE_INTERFACE=lo SIM2REAL_SIM_PRESET=0 source "$root/scripts/load_runtime_env.sh"
robot_dir="$root/configs/robots/$_sim2real_id"
local_dir="$root/configs/local/$_sim2real_id"
if [[ ! -d "$robot_dir" ]]; then
  robot_dir="$(python3 "$root/scripts/robot.py" describe "$_sim2real_id" --field config_dir)"
fi
[[ -d "$robot_dir" ]] || { echo "Missing robot directory: $robot_dir" >&2; exit 78; }
env_template="$root/scripts/templates/robots/$_sim2real_id.env.example"
[[ -f "$env_template" ]] || env_template="$root/scripts/templates/robot.env.example"
copy_missing "$env_template" "$local_dir/runtime.env"
for profile in recorder export; do
  if [[ -n "${selected[$profile]:-}" ]]; then
    copy_missing "$robot_dir/$profile.yaml" "$local_dir/$profile.yaml"
  fi
done
copy_service() {
  local template="$1" name group
  name="${template##*/}"
  group="$(sim2real_config_group "${name%.yaml.example}")"
  [[ -n "${selected[$group]:-}" ]] || return 0
  local dst="$local_dir/$group/${name%.example}"
  if [[ ! -e "$dst" ]]; then
    for previous in "$root/configs/local/$group/${name%.example}" "$root/configs/local/${name%.example}"; do
      if [[ -e "$previous" ]]; then
        echo "Review and move $previous to $dst before initializing" >&2
        exit 78
      fi
    done
  fi
  copy_missing "$template" "$dst"
}
for template in "$robot_dir"/services/*.yaml.example; do
  [[ -f "$template" ]] || continue
  copy_service "$template"
done
drivers="$robot_dir/services/drivers.json"
if [[ -f "$drivers" ]]; then
  paths="$(python3 - "$drivers" <<'PY'
import json
import sys
from pathlib import Path
entries = json.loads(Path(sys.argv[1]).read_text())
if not isinstance(entries, list):
    sys.exit("expected a list of driver templates")
for name in entries:
    if (not isinstance(name, str) or '\n' in name or Path(name).is_absolute()
            or '..' in Path(name).parts or not name.endswith('.yaml.example')):
        sys.exit(f"invalid driver template: {name!r}")
    print(name)
PY
)"
  while IFS= read -r path; do
    [[ -n "$path" ]] || continue
    copy_service "$root/src/hardware/$path"
  done <<< "$paths"
fi
echo "Initialized $_sim2real_id. Fill placeholders in newly created files before use."
