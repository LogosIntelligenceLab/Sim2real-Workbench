#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
set +u
source "$root/.env"
set -u
sender="${SIM2REAL_INSTALL_ROOT:-$root/install}/robot_video_sender/lib/robot_video_sender/video_sender"
[[ -x "$sender" ]] || { echo "Missing video sender: $sender" >&2; exit 1; }
if (( $# > 1 )) || [[ $# == 1 && "$1" != --check ]]; then
  echo "Usage: $0 [--check]" >&2
  exit 2
fi
source "$root/scripts/services/config.sh"
config="$(sim2real_service_config pico-video)"
[[ -f "$config" ]] || { echo "Missing $config. Run scripts/init_local_configs.sh." >&2; exit 1; }
exec "$sender" --config "$config" "$@"
