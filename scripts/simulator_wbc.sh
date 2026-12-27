#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# exec transfers JSON reporting to the native node. Cover launcher failures
# (missing environment, binary, or malformed wrapper options) before exec.
for option in "$@"; do
  if [[ "$option" == --json || "$option" == --describe ]]; then
    report_launcher_error() {
      echo '{"schema_version":1,"ready":false,"realtime":"unchecked","issues":[{"code":"launcher_error","detail":"WBC launcher failed before execution","path":""}]}'
    }
    trap report_launcher_error EXIT
    break
  fi
done
hand_id=""
body_only=false
requested_asset=""
selected_config=""
describe=false
options=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --describe) describe=true; options+=("$1"); shift ;;
    --robot)
      [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || { echo 'Missing robot ID' >&2; exit 2; }
      export SIM2REAL_ROBOT="$2"; shift 2 ;;
    --hand)
      [[ $# -ge 2 && -n "$2" && "$2" != --* && -z "$hand_id" ]] || { echo 'Expected one hand ID' >&2; exit 2; }
      hand_id="$2"; shift 2 ;;
    --body-only) body_only=true; shift ;;
    --motion-ros-asset)
      [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || { echo 'Missing reference asset' >&2; exit 2; }
      requested_asset="$2"; shift 2 ;;
    --robot-io)
      [[ $# -ge 2 && "$2" == "zmq" ]] || { echo 'This launcher requires zmq I/O' >&2; exit 2; }
      shift 2 ;;
    --config)
      [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || { echo '--config requires a YAML file' >&2; exit 2; }
      selected_config="$2"; shift 2 ;;
    *) options+=("$1"); shift ;;
  esac
done
source "$root/.env"
set -u
runtime_robot="${SIM2REAL_ROBOT:-$_sim2real_legacy_robot}"
if "$describe" && [[ -z "$selected_config" ]]; then
  exec "${SIM2REAL_INSTALL_ROOT:-$root/install}/robot_wbc/lib/robot_wbc/wbc_node" "${options[@]}"
fi
# Query once. Keep the required asset last so command substitution preserves
# empty optional fields. Capture the process status before reading its output.
if "$body_only"; then
  [[ -z "$hand_id" || "$hand_id" == none ]] || { echo 'Conflicting hand selection' >&2; exit 2; }
  hand_id=none
fi
hand_id="${hand_id:-${SIM2REAL_HAND:-}}"
lookup=()
if [[ -n "$hand_id" ]]; then lookup=(--hand "$hand_id"); fi
config_field=default_wbc_config
if [[ -n "$selected_config" ]]; then config_field=wbc_config; fi
fields="$(python3 "$root/scripts/robot.py" describe "$runtime_robot" "${lookup[@]}" --fields \
  driver hand_asset "$config_field" asset)"
mapfile -t profile <<< "$fields"
[[ ${#profile[@]} == 4 && -n "${profile[3]}" ]] || { echo 'Incomplete robot profile' >&2; exit 2; }
asset="${profile[3]}"
if ! "$body_only" && [[ -n "${profile[1]}" ]]; then asset="${profile[1]}"; fi
if [[ -n "$requested_asset" ]]; then
  if [[ "$requested_asset" != "$asset" && ( -n "$hand_id" || "$requested_asset" != "${profile[3]}" ) ]]; then
    echo 'Incompatible robot and reference asset' >&2
    exit 2
  fi
  asset="$requested_asset"
fi
if [[ -n "$selected_config" ]]; then
  config="$selected_config"
elif [[ -n "${profile[2]}" ]]; then
  config="${profile[2]}"
else
  echo "No bundled WBC policy for $runtime_robot. Supply --config FILE." >&2
  exit 2
fi
exec "${SIM2REAL_INSTALL_ROOT:-$root/install}/robot_wbc/lib/robot_wbc/wbc_node" \
  --config "$config" \
  --robot-io zmq \
  --low-state-port "${SIM2REAL_SIM_STATE_PORT:-15590}" \
  --low-cmd-port "${SIM2REAL_SIM_COMMAND_PORT:-15591}" \
  --motion-ros-asset "$asset" \
  --action-topic /sim/robot/action \
  --control-status.namespace /sim \
  "${options[@]}"
