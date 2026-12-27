#!/usr/bin/env bash
# Called by the live WBC launcher only after policy and realtime checks.
set -euo pipefail
prefix="${1:?install prefix}/robot_unitree/lib/robot_unitree"
sidecar="$prefix/${2:?robot}_io_sidecar"
interface="${3:?robot interface}"
[[ -x "$sidecar" ]] || { echo "Robot I/O sidecar is not installed: $sidecar" >&2; exit 1; }
"$sidecar" --probe-lowstate --interface "$interface"
exec "$prefix/unitree_release_motion" --interface "$interface"
