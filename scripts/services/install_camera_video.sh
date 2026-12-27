#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
cd "$root"
source "$root/scripts/load_runtime_env.sh"
robot_interface="${SIM2REAL_ROBOT_INTERFACE:-robot0}"
ip link show "$robot_interface" >/dev/null 2>&1 || {
  echo "ROS network interface $robot_interface not found; set SIM2REAL_ROBOT_INTERFACE in configs/local/<robot>/runtime.env" >&2
  exit 1
}
[[ -x .venv/bin/colcon && -x .venv/bin/python ]] || {
  echo "Missing .venv; run 'uv sync --frozen --python 3.10' in $root" >&2
  exit 1
}
if [[ -n "${SIM2REAL_ROS_SETUP:-}" ]]; then
  ros_setup="$SIM2REAL_ROS_SETUP"
elif [[ -f /opt/ros/humble/setup.bash ]]; then
  ros_setup=/opt/ros/humble/setup.bash
else
  ros_setup="$HOME/.local/share/robot-policy-deploy-deps/ros-humble/install/setup.bash"
fi
[[ -f "$ros_setup" ]] || { echo "ROS Humble setup missing; set SIM2REAL_ROS_SETUP" >&2; exit 1; }
set +u
source "$ros_setup"
if [[ -f "$root/install/local_setup.bash" ]]; then source "$root/install/local_setup.bash"; fi
set -u

# The camera node uses the host OpenCV. The vendor initializer is built
# separately with a private OpenCV 4.2 runtime to avoid its OpenCV 4.5 crash.
.venv/bin/colcon build --base-paths src --packages-up-to robot_camera robot_video_sender \
  --cmake-args -DBUILD_SV1=OFF \
    -DPYTHON_EXECUTABLE="$root/.venv/bin/python" \
    -DPython3_EXECUTABLE="$root/.venv/bin/python"
for binary in \
  "$root/install/robot_camera/lib/robot_camera/camera_node" \
  "$root/install/robot_video_sender/lib/robot_video_sender/video_sender"; do
  [[ -x "$binary" ]] || { echo "Build did not produce $binary" >&2; exit 1; }
  dependencies="$(ldd "$binary")"
  [[ "$dependencies" != *'not found'* ]] || { echo "$dependencies" >&2; exit 1; }
done

"$root/src/hardware/camera/scripts/build_sv1_opencv42.sh"
bindir="$HOME/.local/libexec/sim2real"
"$root/scripts/services/install.sh" camera video
"$bindir/camera" head_rgb --check
"$bindir/video" --check
if [[ "$(loginctl show-user "$USER" -p Linger --value)" != yes ]]; then
  if ! sudo -n loginctl enable-linger "$USER"; then
    echo "User lingering is required for boot startup; run: sudo loginctl enable-linger $USER" >&2
    exit 1
  fi
fi
systemctl --user enable sim2real-camera@head_rgb.service sim2real-video.service
systemctl --user restart sim2real-camera@head_rgb.service
systemctl --user restart sim2real-video.service

set +u
source "$root/.env"
set -u
if ! "$root/.venv/bin/python" "$root/src/hardware/camera/test/check_camera_stream.py"; then
  systemctl --user --no-pager -l status sim2real-camera@head_rgb.service sim2real-video.service || true
  journalctl --user --no-pager -u sim2real-camera@head_rgb.service -n 35 || true
  exit 1
fi
"$root/.venv/bin/python" "$root/src/hardware/pico/video_sender/test/check_video_sender.py"
for unit in sim2real-camera@head_rgb.service sim2real-video.service; do
  systemctl --user is-active --quiet "$unit" || { echo "$unit is not active" >&2; exit 1; }
done
echo 'Camera and video sender are installed and streaming.'
