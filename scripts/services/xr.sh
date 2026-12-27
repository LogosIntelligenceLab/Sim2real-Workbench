#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
source "$root/scripts/load_runtime_env.sh"
exec bash "$root/src/hardware/pico/xr_service/run_service.sh" "$@"
