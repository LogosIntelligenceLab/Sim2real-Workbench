#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
source "$root/.env"
source "$root/scripts/services/config.sh"
config="$(sim2real_service_config cameras)"
export SIM2REAL_CAMERA_CONFIG="$config"
exec python3 "$root/scripts/services/camera.py" "$@"
