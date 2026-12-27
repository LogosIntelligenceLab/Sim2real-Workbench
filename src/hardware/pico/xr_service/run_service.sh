#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
service_dir="$(python3 "$here/runtime.py" check)"
if [[ "${1:-}" == --check ]]; then
  echo "$service_dir"
  exit 0
fi
root="$(cd "$here/../../../.." && pwd)"
set +u
source "$root/install/setup.bash"
set -u
source "$root/scripts/ros_dds_env.sh"
case "$(uname -m)" in
  aarch64|arm64) sdk_arch="aarch64" ;;
  x86_64|amd64) sdk_arch="x64" ;;
  *) sdk_arch="$(uname -m)" ;;
esac
sdk_dir="$service_dir/SDK/$sdk_arch"
executable="$service_dir/RoboticsServiceProcess"

if [[ ! -x "$executable" ]]; then
  echo "Missing XRoboToolkit service executable: $executable" >&2
  exit 1
fi

cd "$service_dir"
unset HTTP_PROXY HTTPS_PROXY ALL_PROXY http_proxy https_proxy all_proxy
unset NO_PROXY no_proxy
export LD_LIBRARY_PATH="$service_dir:$service_dir/lib:$sdk_dir:${LD_LIBRARY_PATH:-}"
if [[ -n "${SIM2REAL_XR_QT_PLUGIN_PATH:-}" ]]; then
  export QT_PLUGIN_PATH="$SIM2REAL_XR_QT_PLUGIN_PATH${QT_PLUGIN_PATH:+:$QT_PLUGIN_PATH}"
fi
export QT_QML_PATH="$service_dir/qml:${QT_QML_PATH:-}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"
export HF_HUB_OFFLINE=1 HF_HUB_DISABLE_TELEMETRY=1
exec ./RoboticsServiceProcess
