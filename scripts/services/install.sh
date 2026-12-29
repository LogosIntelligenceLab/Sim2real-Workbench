#!/usr/bin/env bash
# Install user service definitions and stable launch links; activation is explicit.
set -euo pipefail

root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
dry_run=false
reload=true
modules=()
available=()
declare -A definitions=()
for file in "$root"/scripts/services/systemd/sim2real-*.service; do
  unit="${file##*/}"
  [[ "$unit" =~ ^sim2real-([a-z][a-z0-9_-]*)@?\.service$ ]] || { echo "Invalid unit: $unit" >&2; exit 1; }
  module="${BASH_REMATCH[1]}"
  [[ ! ${definitions[$module]+exists} ]] || { echo "Duplicate unit: $module" >&2; exit 1; }
  definitions[$module]="$unit"
  available+=("$module")
done
usage() {
  echo "Usage: $0 [--dry-run] [--no-reload] [${available[*]}]"
  echo 'Without module names, install all service definitions. Services are not enabled or started.'
}
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) dry_run=true ;;
    --no-reload) reload=false ;;
    -h|--help) usage; exit 0 ;;
    *)
      if [[ ! "$1" =~ ^[a-z][a-z0-9_-]*$ || ! ${definitions[$1]+exists} ]]; then
        usage >&2; echo "Unknown service or option: $1" >&2; exit 2
      fi
      modules+=("$1") ;;
  esac
  shift
done
if (( ${#modules[@]} == 0 )); then modules=("${available[@]}"); fi

unitdir="$HOME/.config/systemd/user"
bindir="$HOME/.local/libexec/sim2real"
units=()
for module in "${modules[@]}"; do
  units+=("${definitions[$module]}")
  [[ -x "$root/scripts/services/$module.sh" ]] || { echo "Missing launcher for $module" >&2; exit 1; }
done
for unit in "${units[@]}"; do
  [[ -f "$root/scripts/services/systemd/$unit" ]] || { echo "Missing $unit" >&2; exit 1; }
done
if ! "$dry_run"; then mkdir -p "$unitdir" "$bindir"; fi
for module in "${modules[@]}"; do
  echo "$bindir/$module -> $root/scripts/services/$module.sh"
  if ! "$dry_run"; then ln -sfn "$root/scripts/services/$module.sh" "$bindir/$module"; fi
done
for unit in "${units[@]}"; do
  echo "$unitdir/$unit -> $root/scripts/services/systemd/$unit"
  if ! "$dry_run"; then ln -sfn "$root/scripts/services/systemd/$unit" "$unitdir/$unit"; fi

  # systemctl enable may link instances and .wants entries straight to a
  # checkout. Updating only the top-level template leaves those links stale.
  for link in "$unitdir"/*.service "$unitdir"/*.wants/*.service; do
    [[ -L "$link" && "$link" != "$unitdir/$unit" ]] || continue
    name="${link##*/}"
    if [[ "$unit" == *@.service ]]; then
      [[ "$name" == "${unit%@.service}@"*.service ]] || continue
    else
      [[ "$name" == "$unit" ]] || continue
    fi
    target="$root/scripts/services/systemd/$unit"
    previous="$(readlink "$link")"
    [[ "$previous" != "$target" ]] || continue
    case "$previous" in
      */deploy/"$unit"|*/deploy/systemd/"$unit"|*/scripts/systemd/"$unit"|*/scripts/services/systemd/"$unit")
        echo "$link -> $target"
        if ! "$dry_run"; then ln -sfn "$target" "$link"; fi ;;
    esac
  done
done
if "$reload" && ! "$dry_run"; then systemctl --user daemon-reload; fi
if "$dry_run"; then
  echo 'Dry run complete; no files or services changed.'
else
  echo 'Service files installed. Use systemctl --user enable/start/restart explicitly when ready.'
fi
