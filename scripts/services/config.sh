# Service launchers and local initialization share one directory layout.
sim2real_config_group() {
  case "$1" in
    cameras|cameras-*|camera-*) echo camera ;;
    hands|hands-*|hand-*) echo hand ;;
    pico-video|pico-video-*) echo video ;;
    voice|voice-*) echo voice ;;
    temperature|temperature-*) echo temperature ;;
    *) echo "Unknown service configuration: $1" >&2; return 78 ;;
  esac
}

sim2real_service_config() {
  local id="${SIM2REAL_ROBOT:-${_sim2real_legacy_robot:-}}" name="$1" group
  if [[ ! "$id" =~ ^[a-z][a-z0-9_]{0,63}$ ]]; then
    echo "Invalid service robot ID" >&2
    return 78
  fi
  group="$(sim2real_config_group "$name")" || return
  printf '%s\n' "$root/configs/local/$id/$group/$name.yaml"
}
