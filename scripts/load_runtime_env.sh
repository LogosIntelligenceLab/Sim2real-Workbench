# Source local workstation settings before initializing ROS or device services.
_sim2real_interface_for_mac() {
  local mac="${1,,}" net_dir="${2:-/sys/class/net}"
  local device address interface=""
  if [[ ! "$mac" =~ ^([0-9a-f]{2}:){5}[0-9a-f]{2}$ ]]; then
    echo "Invalid SIM2REAL_ROBOT_INTERFACE_MAC: $mac" >&2
    return 1
  fi
  for device in "$net_dir"/*; do
    [[ -r "$device/address" ]] || continue
    read -r address < "$device/address" || continue
    [[ "${address,,}" == "$mac" ]] || continue
    if [[ -n "$interface" ]]; then
      echo "Multiple interfaces match robot MAC $mac; refusing to choose" >&2
      return 1
    fi
    interface="${device##*/}"
  done
  if [[ -z "$interface" ]]; then
    echo "Robot interface with MAC $mac is unavailable; check the device and the selected robot runtime.env" >&2
    return 1
  fi
  printf '%s\n' "$interface"
}

_sim2real_selected_env=()
for _sim2real_key in SIM2REAL_ROBOT SIM2REAL_HAND SIM2REAL_ROBOT_INTERFACE SIM2REAL_INSTANCE_INTERFACE \
    ROS_DOMAIN_ID SIM2REAL_SIM_PRESET SIM2REAL_SIM_DOMAIN_ID; do
  if [[ -v $_sim2real_key ]]; then _sim2real_selected_env+=("$_sim2real_key=${!_sim2real_key}"); fi
done
_sim2real_config_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
_sim2real_source_env() {
  [[ -f "$1" ]] || return 0
  case "$-" in
    *a*) source "$1" ;;
    *) set -a; source "$1"; set +a ;;
  esac
}
_sim2real_source_env "$_sim2real_config_root/configs/local/runtime.env"
for _sim2real_value in "${_sim2real_selected_env[@]}"; do export "$_sim2real_value"; done

# Keep the default local so an external instance can select its own robot.
_sim2real_legacy_robot=g1
_sim2real_id="${SIM2REAL_ROBOT:-$_sim2real_legacy_robot}"
if [[ "${SIM2REAL_SIM_PRESET:-}" == 1 ]]; then
  _sim2real_id="${SIM2REAL_PRESET_ROBOT:-$_sim2real_id}"
fi
if [[ ! "$_sim2real_id" =~ ^[a-z][a-z0-9_]{0,63}$ ]]; then
  echo "Invalid robot ID" >&2
  return 1
fi
_sim2real_source_env "$_sim2real_config_root/configs/local/$_sim2real_id/runtime.env"
for _sim2real_value in "${_sim2real_selected_env[@]}"; do export "$_sim2real_value"; done
unset _sim2real_config_root _sim2real_selected_env _sim2real_key _sim2real_value
unset -f _sim2real_source_env

# Presets always use loopback regardless of hardware settings.
if [[ "${SIM2REAL_SIM_PRESET:-}" == 1 ]]; then
  unset SIM2REAL_ROBOT_INTERFACE_MAC
  export SIM2REAL_ROBOT="$_sim2real_id" SIM2REAL_ROBOT_INTERFACE=lo
  export ROS_DOMAIN_ID="${SIM2REAL_SIM_DOMAIN_ID:-37}"
elif [[ -n "${SIM2REAL_INSTANCE_INTERFACE:-}" ]]; then
  # Only a NIC explicitly selected in the instance YAML overrides the workstation MAC.
  unset SIM2REAL_ROBOT_INTERFACE_MAC
  export SIM2REAL_ROBOT_INTERFACE="$SIM2REAL_INSTANCE_INTERFACE"
fi

# Resolve the hardware identity on every launch, independently of eth0/eth1 order.
if [[ -n "${SIM2REAL_ROBOT_INTERFACE_MAC:-}" ]]; then
  SIM2REAL_ROBOT_INTERFACE="$(_sim2real_interface_for_mac "$SIM2REAL_ROBOT_INTERFACE_MAC")" || {
    unset SIM2REAL_ROBOT_INTERFACE
    return 1
  }
  export SIM2REAL_ROBOT_INTERFACE
fi
