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
requested_interface=""
mode=--check
selected_config=""
describe=false
options=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --describe) describe=true; options+=("$1"); shift ;;
    --voice-helper) echo 'Configure the voice service in voice.yaml' >&2; exit 2 ;;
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
    --robot-interface)
      [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || { echo 'Missing robot interface' >&2; exit 2; }
      requested_interface="$2"
      shift 2 ;;
    --robot-io)
      [[ $# -ge 2 && "$2" == "inline" ]] || { echo 'This launcher requires inline I/O' >&2; exit 2; }
      shift 2 ;;
    --config)
      [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || { echo '--config requires a YAML file' >&2; exit 2; }
      selected_config="$2"; shift 2 ;;
    --check|--check-live|--run) mode="$1"; shift ;;
    *) options+=("$1"); shift ;;
  esac
done
source "$root/.env"
set -u
if [[ -n "$requested_interface" ]]; then export SIM2REAL_ROBOT_INTERFACE="$requested_interface"; fi
wbc="${SIM2REAL_INSTALL_ROOT:-$root/install}/robot_wbc/lib/robot_wbc/wbc_node"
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
  startup_driver hand_asset "$config_field" asset)"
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
startup_driver="${profile[0]}"
if [[ -n "$selected_config" ]]; then
  config="$selected_config"
elif [[ -n "${profile[2]}" ]]; then
  config="${profile[2]}"
else
  echo "No bundled WBC policy for $runtime_robot. Supply --config FILE." >&2
  exit 2
fi
export SIM2REAL_ROBOT="$runtime_robot"
if "$describe"; then mode=--check; fi
if [[ "$mode" == --run ]]; then
  for option in "${options[@]}"; do
    if [[ "$option" == --json ]]; then
      echo '--json is available only with --describe, --check or --check-live' >&2
      exit 2
    fi
  done
fi
case "$mode" in
  --check)
    exec "$wbc" --config "$config" --robot-io inline --motion-ros-asset "$asset" \
      --robot-interface "$SIM2REAL_ROBOT_INTERFACE" "${options[@]}" --check
    ;;
  --check-live)
    exec "$wbc" --config "$config" --robot-io inline --motion-ros-asset "$asset" \
      --robot-interface "$SIM2REAL_ROBOT_INTERFACE" "${options[@]}" --check-live
    ;;
  --run)
    live_block="${XDG_STATE_HOME:-$HOME/.local/state}/sim2real/wbc-live-disabled"
    if [[ -f "$live_block" ]]; then
      echo "Robot live WBC is disabled: $(cat "$live_block")" >&2
      exit 1
    fi
    "$wbc" --config "$config" --robot-io inline --motion-ros-asset "$asset" \
      --robot-interface "$SIM2REAL_ROBOT_INTERFACE" "${options[@]}" --check-live
    # External adapters own their read-only probe, exclusive acquisition and shutdown.
    if [[ -n "$startup_driver" ]]; then
      bash "$root/src/hardware/$startup_driver/prepare_control.sh" \
        "${SIM2REAL_INSTALL_ROOT:-$root/install}" "$runtime_robot" "$SIM2REAL_ROBOT_INTERFACE"
    fi
    exec "$wbc" \
      --config "$config" \
      --robot-io inline \
      --robot-interface "$SIM2REAL_ROBOT_INTERFACE" \
      --motion-ros-asset "$asset" \
      --action-topic /robot/action \
      --control-status.namespace '' \
      "${options[@]}"
    ;;
  *)
    echo "usage: $0 [--body-only] [--config FILE] --check | --check-live | --run [WBC options]" >&2
    exit 2
    ;;
esac
