#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
command -v npm >/dev/null 2>&1 || { echo 'Node.js and npm are required to build Workbench' >&2; exit 1; }
cd "$root/src/workbench/frontend"
npm ci
npm run build
cd "$root"
set +u
source "$root/.env"
set -u
"$root/.venv/bin/colcon" build --base-paths src --packages-up-to robot_workbench --cmake-clean-cache
binary="$root/install/robot_workbench/lib/robot_workbench/workbench"
[[ -x "$binary" ]] || { echo "Workbench executable missing: $binary" >&2; exit 1; }
[[ -s "$root/install/robot_workbench/share/robot_workbench/web/index.html" ]] || {
  echo 'Workbench frontend was not installed' >&2; exit 1;
}
set +u
source "$root/.env"
set -u
for package in robot_common robot_workbench; do
  ros2 pkg prefix "$package" >/dev/null || { echo "ROS package not discoverable: $package" >&2; exit 1; }
done
