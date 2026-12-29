# Service launchers and local initialization share one directory layout.
sim2real_config_groups() {
  local definition group flag stem
  for definition in "$root"/scripts/services/checks/*.conf; do
    read -r flag stem < "$definition" || return 78
    [[ -n "$stem" ]] || continue
    group="${definition##*/}"
    echo "${group%.conf}"
  done
}

sim2real_config_group() {
  local definition group flag stem match=""
  for definition in "$root"/scripts/services/checks/*.conf; do
    read -r flag stem < "$definition" || return 78
    [[ -n "$stem" ]] || continue
    group="${definition##*/}"
    group="${group%.conf}"
    case "$1" in
      "$stem"|"$stem"-*|"$group"-*)
        [[ -z "$match" ]] || { echo "Ambiguous service configuration: $1" >&2; return 78; }
        match="$group" ;;
    esac
  done
  [[ -n "$match" ]] || { echo "Unknown service configuration: $1" >&2; return 78; }
  echo "$match"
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
