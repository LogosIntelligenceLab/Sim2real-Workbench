#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../../../.." && pwd)"
if [[ "${1:-}" == --help ]]; then
  echo "Usage: bash $0"
  echo 'Build and install the S858 MJPEG bandwidth override for L4T 35.3.1 / 5.10.104-tegra.'
  echo 'The running driver is not reloaded; future module loads use the installed configuration.'
  exit 0
fi
[[ "$#" == 0 ]] || { echo "Usage: bash $0" >&2; exit 2; }
kernel_release="$(uname -r)"
if [[ "$kernel_release" != 5.10.104-tegra || "$(uname -m)" != aarch64 ]] ||
   ! grep -Eq '^# R35 .*REVISION: 3\.1,' /etc/nv_tegra_release; then
  echo 'This override is validated only for L4T 35.3.1 / 5.10.104-tegra aarch64.' >&2
  exit 1
fi
for command in curl make gcc patch modinfo modprobe depmod sha256sum; do
  command -v "$command" >/dev/null || { echo "Missing build tool: $command" >&2; exit 1; }
done
headers="/lib/modules/$kernel_release/build"
[[ -f "$headers/Makefile" ]] || { echo "Missing kernel headers: $headers" >&2; exit 1; }
as_root=()
if (( EUID != 0 )); then as_root=(sudo -n); fi
"${as_root[@]}" true

source_commit=78c2b512f23554067081db44a45ae59309bc6917
source_url="https://gitlab.com/nvidia/nv-tegra/linux-5.10/-/raw/$source_commit/drivers/media/usb/uvc"
build_root="$root/out/s858-uvc/$kernel_release"
source_dir="$build_root/source"
mkdir -p "$source_dir"
for source_name in Makefile uvc_ctrl.c uvc_debugfs.c uvc_driver.c uvc_entity.c \
  uvc_isight.c uvc_metadata.c uvc_queue.c uvc_status.c uvc_v4l2.c uvc_video.c uvcvideo.h; do
  curl --retry 2 --connect-timeout 10 --max-time 60 -LsSf \
    "$source_url/$source_name" -o "$source_dir/$source_name"
done
patch --batch --forward -p1 -d "$source_dir" < "$root/src/hardware/camera/patches/s858-mjpeg-bandwidth.patch"
make -C "$headers" M="$source_dir" -j2 modules
module="$source_dir/uvcvideo.ko"
vermagic="$(modinfo -F vermagic "$module")"
[[ "${vermagic%% *}" == "$kernel_release" ]] || { echo 'Module kernel version mismatch' >&2; exit 1; }
modinfo -p "$module" | grep -q '^s858_mjpeg_payload_cap:'

target="/lib/modules/$kernel_release/updates/sim2real/uvcvideo.ko"
config=/etc/modprobe.d/sim2real-s858-uvc.conf
sha256sum "/lib/modules/$kernel_release/kernel/drivers/media/usb/uvc/uvcvideo.ko" \
  > "$build_root/stock-module.sha256"
"${as_root[@]}" install -D -m 644 "$module" "$target"
"${as_root[@]}" install -m 644 "$root/src/hardware/camera/drivers/uvc/s858-uvc.conf" "$config"
"${as_root[@]}" depmod -a "$kernel_release"
[[ "$(modinfo -F filename uvcvideo)" == "$target" ]] || {
  echo "Module lookup did not select $target" >&2
  exit 1
}
modprobe --show-depends uvcvideo
sha256sum "$target" > "$build_root/installed-module.sha256"
echo "Installed boot-time UVC override: $target"
echo "Installed module parameters: $config"
