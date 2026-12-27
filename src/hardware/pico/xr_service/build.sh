#!/usr/bin/env bash
# Build/test/install only. Never starts services or sends robot commands.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../../../.." && pwd)"
if [[ -f "$root/install/setup.bash" ]]; then
  set +u
  source "$root/install/setup.bash"
  set -u
fi
export HF_HUB_OFFLINE=1 HF_HUB_DISABLE_TELEMETRY=1
if [[ -n "${XR_TOOLKIT_ROOT:-}" ]]; then
  export XR_TOOLKIT_ROOT="$(realpath "$XR_TOOLKIT_ROOT")"
fi
python3 "$here/runtime.py" source
if python3 "$here/runtime.py" check --match-source >/dev/null 2>&1; then
  echo 'XR service already matches this checkout.'
  exit 0
fi
cmake_bin="${CMAKE_BIN:-cmake}"
build="$root/build/xr_service_runtime"
mkdir -p "$root/out/xr_service"
exec 9>"$root/out/xr_service/build.lock"
flock 9
identity="$(python3 "$here/runtime.py" identity)"
stage="$(mktemp -d "$root/out/xr_service/.install-XXXXXXXX")"
trap 'rm -rf -- "$stage"' EXIT
prefix="${CMAKE_PREFIX_PATH:-}"
prefix="${prefix//:/;}"
for dependency in "${XR_QT_PREFIX:-}" "${XR_GRPC_PREFIX:-}"; do
  if [[ -n "$dependency" ]]; then prefix="$dependency${prefix:+;$prefix}"; fi
done
"$cmake_bin" -S "$here" -B "$build" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$prefix" -DCMAKE_INSTALL_PREFIX="$stage"
"$cmake_bin" --build "$build" --parallel "${XR_BUILD_JOBS:-2}"
"$(dirname "$(command -v "$cmake_bin")")/ctest" --test-dir "$build" --output-on-failure
"$cmake_bin" --install "$build"
if [[ "$identity" != "$(python3 "$here/runtime.py" identity)" ]]; then
  echo 'XR sources changed during the build; rerun to build one consistent revision.' >&2
  exit 1
fi
python3 "$here/runtime.py" seal "$stage"
python3 "$here/runtime.py" check "$stage" --match-source
# Preserve old releases for running processes and rollback. Publish only a tested build.
release="$root/out/xr_service/${identity:0:16}-$(date +%s)-$$"
mv "$stage" "$release"
ln -s "$(basename "$release")" "$root/out/xr_service/current.new"
mv -Tf "$root/out/xr_service/current.new" "$root/out/xr_service/current"
echo "Installed managed XR service: $release (services were not restarted)"
