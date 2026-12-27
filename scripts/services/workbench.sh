#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
# Choose the device environment before sourcing ROS, even for CLI preflight.
args=("$@")
for ((i=0; i<${#args[@]}; ++i)); do
  case "${args[i]}" in
    --preset) export SIM2REAL_SIM_PRESET=1 ;;
    --robot)
      [[ -n "${args[i+1]:-}" ]] || { echo 'Missing robot ID' >&2; exit 2; }
      export SIM2REAL_ROBOT="${args[i+1]}" ;;
  esac
done
export SIM2REAL_WORKSPACE="$root"
set +u
source "$root/.env"
set -u
# Explicit CLI arguments (including runtime.py instances) take precedence.
if [[ -n "${SIM2REAL_WORKBENCH_STATE_DIR:-}" ]]; then
  set -- --state-dir "$SIM2REAL_WORKBENCH_STATE_DIR" "$@"
fi
exec "${SIM2REAL_INSTALL_ROOT:-$root/install}/robot_workbench/lib/robot_workbench/workbench" "$@"
