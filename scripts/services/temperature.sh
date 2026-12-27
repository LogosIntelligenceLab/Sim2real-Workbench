#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
set +u
source "$root/.env"
set -u
if [[ "${SIM2REAL_SIM_PRESET:-}" == 1 ]]; then
  echo "Temperature monitoring is disabled for simulation presets" >&2
  exit 78
fi
robot="${SIM2REAL_ROBOT:-$_sim2real_legacy_robot}"
node="${SIM2REAL_INSTALL_ROOT:-$root/install}/robot_temperature/lib/robot_temperature/temperature_node"
[[ -x "$node" ]] || { echo "No temperature monitor installed for $robot" >&2; exit 78; }
if [[ "${1:-}" == --list-drivers ]]; then exec "$node" --list-drivers; fi
provider="$(python3 "$root/scripts/robot.py" describe "$robot" --field temperature_provider)" || exit 78
source "$root/scripts/services/config.sh"
config="$(sim2real_service_config temperature)"
[[ -f "$config" ]] || { echo "Missing temperature configuration: $config" >&2; exit 78; }
exec "$node" --config "$config" --robot "$robot" --provider "$provider" --log-dir "$root/data/temperature/$robot" "$@"
