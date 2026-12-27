#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
set +u
source "$root/.env"
set -u
if [[ "${SIM2REAL_SIM_PRESET:-}" == 1 ]]; then
  echo "Voice service is disabled for simulation presets" >&2
  exit 78
fi
robot="${SIM2REAL_ROBOT:-$_sim2real_legacy_robot}"
provider="$(python3 "$root/scripts/robot.py" describe "$robot" --field voice_provider)" || exit 78
node="${SIM2REAL_INSTALL_ROOT:-$root/install}/robot_voice/lib/robot_voice/voice_node"
source "$root/scripts/services/config.sh"
config="$(sim2real_service_config voice)"
state="${SIM2REAL_WORKBENCH_STATE_DIR:-${XDG_STATE_HOME:-$HOME/.local/state}/sim2real/workbench}"
exec "$node" --config "$config" --robot "$robot" --provider "$provider" --language-file "$state/language.json" "$@"
