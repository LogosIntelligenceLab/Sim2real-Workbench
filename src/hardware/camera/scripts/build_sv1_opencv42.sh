#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../../../.." && pwd)"
sdk="${UNITREE_CAMERA_SDK:-$root/out/deps/UnitreeCameraSDK}"
output="${1:-$HOME/.local/libexec/sim2real/sv1_camera_init_opencv42}"
output="$(readlink -m "$output")"
version='4.2.0+dfsg-5'

if [[ "$(uname -m)" != aarch64 || "$(. /etc/os-release; echo "$ID:$VERSION_ID")" != ubuntu:20.04 ]]; then
  echo 'SV1 SDK bundle supports Ubuntu 20.04 aarch64 only; refusing an unverified ABI' >&2
  exit 1
fi
for command in apt dpkg-deb c++ sha256sum ldd; do
  command -v "$command" >/dev/null || { echo "Missing build tool: $command" >&2; exit 1; }
done
[[ -f "$sdk/include/UnitreeCameraSDK.hpp" ]] || { echo "UnitreeCameraSDK not found: $sdk (set UNITREE_CAMERA_SDK)" >&2; exit 1; }

# These are the vendor archives tested with OpenCV 4.2. A changed SDK needs ABI validation first.
(
  cd "$sdk"
  sha256sum -c "$root/src/hardware/camera/vendor/UnitreeCameraSDK/SHA256SUMS"
) || { echo 'UnitreeCameraSDK differs from the tested version. See src/hardware/camera/README.md.' >&2; exit 1; }

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
dev_packages=(
  libopencv-dev libopencv-core-dev libopencv-imgproc-dev
  libopencv-videoio-dev libopencv-imgcodecs-dev libopencv-calib3d-dev
  libopencv-features2d-dev libopencv-flann-dev libopencv-dnn-dev
  libopencv-highgui-dev libopencv-ml-dev libopencv-objdetect-dev
  libopencv-photo-dev libopencv-shape-dev libopencv-stitching-dev
  libopencv-superres-dev libopencv-video-dev libopencv-videostab-dev
  libopencv-viz-dev
)
runtime_packages=(
  libopencv-core4.2 libopencv-imgproc4.2 libopencv-videoio4.2
  libopencv-imgcodecs4.2 libopencv-calib3d4.2
  libopencv-features2d4.2 libopencv-flann4.2
)
versioned=()
for package in "${dev_packages[@]}" "${runtime_packages[@]}"; do versioned+=("$package=$version"); done
mkdir -p "$work/debs" "$work/root" "$work/opencv42"
(
  cd "$work/debs"
  apt download "${versioned[@]}"
)
for package_file in "$work"/debs/*.deb; do dpkg-deb -x "$package_file" "$work/root"; done

headers="$work/root/usr/include/opencv4"
libraries="$work/root/usr/lib/aarch64-linux-gnu"
if ! grep -Eq 'CV_VERSION_MINOR[[:space:]]+2$' "$headers/opencv2/core/version.hpp"; then
  echo 'OpenCV 4.2 headers were not extracted' >&2
  exit 1
fi
cp -a "$libraries"/libopencv*.so.4.2* "$work/opencv42/"

c++ -std=c++17 -O2 -I"$headers" -I"$sdk/include" \
  "$root/src/hardware/camera/drivers/sv1/sv1_camera_init.cpp" \
  -o "$work/sv1_camera_init_opencv42" \
  "$sdk/lib/arm64/libunitree_camera.a" \
  "$sdk/lib/arm64/libtstc_V4L2_xu_camera.a" \
  "$sdk/lib/arm64/libsystemlog.a" \
  "$libraries/libopencv_videoio.so.4.2" \
  "$libraries/libopencv_calib3d.so.4.2" \
  "$libraries/libopencv_imgcodecs.so.4.2" \
  "$libraries/libopencv_features2d.so.4.2" \
  "$libraries/libopencv_imgproc.so.4.2" \
  "$libraries/libopencv_flann.so.4.2" \
  "$libraries/libopencv_core.so.4.2" \
  -Wl,--disable-new-dtags '-Wl,-rpath,$ORIGIN/opencv42' -ludev -lpthread

dependencies="$(ldd "$work/sv1_camera_init_opencv42")"
if [[ "$dependencies" == *'not found'* || "$dependencies" == *'libopencv_core.so.4.5'* ]] ||
   grep -E 'libopencv_.* => ' <<<"$dependencies" | grep -Fv "$work/opencv42/"; then
  echo "$dependencies" >&2
  echo 'SV1 initializer has missing or non-bundled OpenCV dependencies' >&2
  exit 1
fi

target_dir="$(dirname "$output")"
mkdir -p "$target_dir/opencv42"
cp -a "$work/opencv42/". "$target_dir/opencv42/"
install -m 755 "$work/sv1_camera_init_opencv42" "$output"
dependencies="$(ldd "$output")"
if [[ "$dependencies" == *'not found'* ]] ||
   grep -E 'libopencv_.* => ' <<<"$dependencies" | grep -Fv "$target_dir/opencv42/"; then
  echo "$dependencies" >&2
  echo 'Installed SV1 initializer failed dependency validation' >&2
  exit 1
fi
echo "Installed OpenCV 4.2 SV1 initializer: $output"
