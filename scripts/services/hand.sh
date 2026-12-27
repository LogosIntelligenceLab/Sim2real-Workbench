#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
if [[ ! ${1:-} =~ ^[a-zA-Z_][a-zA-Z0-9_]*$ || "$1" == left || "$1" == right || $# -gt 2 ||
      ( $# == 2 && "$2" != --read-only && "$2" != --check-driver ) ]]; then
  echo "usage: $0 INSTANCE [--read-only | --check-driver]" >&2
  exit 2
fi
source "$root/.env"
set -u
export SIM2REAL_HAND_INSTANCE="$1"
source "$root/scripts/services/config.sh"
config="$(sim2real_service_config hands)"
shift
[[ -f "$config" ]] || { echo "Missing $config. Run scripts/init_local_configs.sh and configure the hand driver." >&2; exit 1; }
exec "${SIM2REAL_INSTALL_ROOT:-$root/install}/robot_hand/lib/robot_hand/hand_node" --config "$config" --instance "$SIM2REAL_HAND_INSTANCE" "$@"
