#!/usr/bin/env bash
# Install to this checkout. No system packages, devices or services are changed.
set -euo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"

usage() {
  cat <<'EOF'
Usage: ./install.sh [PROFILE] [--tests] [--dry-run] [--with-onnx] [--with-umr]
  minimal           Shared interfaces, body description and core utilities
  default           Preview, Reference and SMR (used when no profile is given)
  preview           MuJoCo, camera preview and Workbench
  human-input       Standard human pose input, device adapters and buffering
  retarget          Standalone GMR and human input
  planner           Planner library, replay reader and offline planner_check
  reference         Unified GMR and replay publisher without VLA or Python worker
  wbc               Native policies, control core and RobotIO driver support
  platform          Third-party RobotIO, Reference, WBC, Workbench and recording
  camera            Camera bridge, UVC and SV1 drivers, ROS image preview
  hand              Hand bridge and optional Revo2 driver
  temperature       Multi-source temperature service, hand telemetry and voice
  voice             Host-local voice service (driver installed separately)
  unitree           Unitree SDK2 transport and selected robot adapters
  dataset           Offline audit, LeRobot conversion and visualization
  simulation        Preview, replay, native Reference and WBC, MCAP and export
  recording         Standalone MCAP recorder and readback checks
  full              All ROS packages, hardware support and UMR and SMR

--tests builds test targets without starting them. --dry-run prints planned commands.
--with-onnx adds SMR to retarget/reference and enables MotionPlanner with its model.
--with-umr adds UMR to retarget, reference or simulation without a hardware SDK.
Set SIM2REAL_ROS_SETUP to a Humble setup.bash outside /opt/ros.
unitree and full require UNITREE_SDK_ROOT (default out/deps/unitree_sdk2).
  SIM2REAL_UNITREE_MODELS='g1'    Select one or more robot adapters.
  SIM2REAL_UNITREE_VOICE=OFF           Omit voice support for G1.
  SIM2REAL_UNITREE_TEMPERATURE=OFF     Omit the HG temperature driver.
Set BRAINCO_SDK_ROOT to build the Revo2 plugin for hand or full. XR is built separately.
EOF
}
profile=
dry_run=false
testing=OFF
onnx=OFF
umr=OFF
for arg in "$@"; do
  case "$arg" in
    --tests) testing=ON ;;
    --with-onnx) onnx=ON ;;
    --with-umr) umr=ON ;;
    --dry-run) dry_run=true ;;
    -h|--help) usage; exit 0 ;;
    default|minimal|preview|human-input|retarget|planner|reference|wbc|platform|camera|hand|voice|temperature|unitree|dataset|simulation|recording|full)
      if [[ -n "$profile" ]]; then usage >&2; exit 2; fi
      profile="$arg" ;;
    *) usage >&2; exit 2 ;;
  esac
done
profile="${profile:-default}"
if [[ "$onnx" == ON && ! "$profile" =~ ^(default|retarget|planner|reference|platform|simulation|full|wbc)$ ]]; then
  echo "--with-onnx does not apply to $profile" >&2
  exit 2
fi
if [[ "$umr" == ON && ! "$profile" =~ ^(retarget|reference|simulation|full)$ ]]; then
  echo "--with-umr requires retarget, reference, simulation or full" >&2
  exit 2
fi

# Each profile lists entry points only. colcon resolves their package dependencies.
groups=()
unitree=OFF
viewer=OFF
workbench=OFF
adapters=OFF
dataset=OFF
case "$profile" in
  minimal) packages=(robot_interfaces robot_description robot_common) ;;
  human-input) packages=(robot_human_input) ;;
  retarget) packages=(robot_retarget); viewer=ON ;;
  planner) packages=(robot_planner) ;;
  reference) packages=(robot_reference); viewer=ON ;;
  wbc)
    packages=(robot_wbc)
    onnx=ON
    if [[ "$testing" == ON ]]; then groups+=(wbc-test); fi ;;
  camera) packages=(robot_camera) ;;
  hand) packages=(robot_hand) ;;
  voice) packages=(robot_voice) ;;
  temperature) packages=(robot_temperature robot_voice robot_description) ;;
  unitree) packages=(robot_unitree robot_voice robot_temperature); unitree=ON ;;
  dataset) packages=(robot_dataset_tools); dataset=ON ;;
  recording) packages=(robot_recorder unitree_hg); groups=(recording) ;;
  platform)
    packages=(robot_wbc robot_reference robot_simulator robot_workbench robot_camera robot_hand robot_recorder robot_voice robot_temperature)
    groups=(recording)
    viewer=ON
    workbench=ON
    onnx=ON ;;
  default|preview|simulation|full)
    workbench=ON
    viewer=ON
    packages=(robot_camera robot_simulator robot_workbench)
    if [[ "$profile" == default ]]; then
      onnx=ON
      packages+=(robot_reference)
    elif [[ "$profile" != preview ]]; then
      onnx=ON
      adapters=ON
      dataset=ON
      packages+=(robot_reference robot_wbc robot_recorder robot_dataset_tools)
    fi
    if [[ "$profile" == full ]]; then
      unitree=ON
      umr=ON
      packages+=(robot_hand robot_video_sender robot_unitree robot_voice robot_temperature)
    fi ;;
esac
if [[ "$viewer" == ON ]]; then groups+=(viewer); fi
if [[ "$onnx" == ON ]]; then
  groups+=(inference)
  # Compose plugins at install time. Neither host package depends on SMR.
  if [[ " ${packages[*]} " =~ " robot_retarget " || " ${packages[*]} " =~ " robot_reference " ]]; then
    packages+=(robot_smr)
  fi
fi
if [[ "$dataset" == ON ]]; then groups+=(export); fi

# colcon evaluates package.xml before CMake; keep both decisions in sync.
export SIM2REAL_WITH_UNITREE=0 SIM2REAL_WITH_VIEWER=0 SIM2REAL_WITH_VLA=0 SIM2REAL_WITH_PYTHON_BACKEND=0
if [[ "$adapters" == ON ]]; then SIM2REAL_WITH_VLA=1; SIM2REAL_WITH_PYTHON_BACKEND=1; fi
if [[ "$unitree" == ON ]]; then SIM2REAL_WITH_UNITREE=1; fi
if [[ "$viewer" == ON ]]; then SIM2REAL_WITH_VIEWER=1; fi
ros_setup="${SIM2REAL_ROS_SETUP:-/opt/ros/humble/setup.bash}"
if [[ -z "${SIM2REAL_ROS_SETUP:-}" && ! -f "$ros_setup" ]]; then
  ros_setup="$HOME/.local/share/robot-policy-deploy-deps/ros-humble/install/setup.bash"
fi
if ! "$dry_run"; then
  [[ -f "$ros_setup" ]] || { echo "Set SIM2REAL_ROS_SETUP to a Humble setup.bash." >&2; exit 1; }
  command -v uv >/dev/null || { echo 'uv is required.' >&2; exit 1; }
  if [[ "$workbench" == ON ]]; then
    command -v npm >/dev/null || { echo 'Install Node.js 22+ with npm for Workbench.' >&2; exit 1; }
  fi
fi
run() {
  if "$dry_run"; then
    printf '%q ' "$@"
    printf '\n'
  else
    "$@"
  fi
}

echo "Profile $profile (SIM2REAL_WITH_UNITREE=$SIM2REAL_WITH_UNITREE SIM2REAL_WITH_VIEWER=$SIM2REAL_WITH_VIEWER)"
sync=(uv sync --frozen --python 3.10 --no-default-groups --inexact)
for group in "${groups[@]}"; do sync+=(--group "$group"); done
if [[ "$dataset" == ON ]]; then
  sync+=(--extra replay)
  if [[ "$testing" == ON ]]; then sync+=(--group dataset-test); fi
fi
export UV_PROJECT_ENVIRONMENT="$PWD/.venv"
run "${sync[@]}"
local_configs=(runtime)
for package in "${packages[@]}"; do
  case "$package" in
    robot_camera|robot_hand|robot_voice|robot_temperature) local_configs+=("${package#robot_}") ;;
    robot_video_sender) local_configs+=(video) ;;
  esac
done
run bash scripts/init_local_configs.sh "${local_configs[@]}"
set +u
run source "$ros_setup"
set -u
export PATH="$PWD/.venv/bin:$PATH"
if [[ "$workbench" == ON ]]; then
  run npm --prefix src/workbench/frontend ci --no-audit
  run npm --prefix src/workbench/frontend run build
fi
py="$PWD/.venv/bin/python"
cmake_args=(--no-warn-unused-cli -DCMAKE_BUILD_TYPE=Release "-DBUILD_TESTING=$testing"
  "-DPYTHON_EXECUTABLE=$py" "-DPython3_EXECUTABLE=$py"
  "-DSIM2REAL_WITH_ONNX=$onnx" "-DSIM2REAL_WITH_VIEWER=$viewer"
  "-DSIM2REAL_WITH_UNITREE=$unitree" "-DROBOT_RETARGET_WITH_UMR=$umr"
  "-DSIM2REAL_WITH_VLA=$adapters" "-DSIM2REAL_WITH_PYTHON_BACKEND=$adapters")
if [[ "$umr" == ON && ! -s "src/motion/retarget/vendor/clarabel/lib/$(uname -m)/libclarabel_c.so" ]]; then
  run "$py" src/motion/retarget/tools/bootstrap_umr_native.py
fi
if [[ "$unitree" == ON ]]; then
  # Let the package own the adapter list, including after a single-model install.
  if [[ -v SIM2REAL_UNITREE_MODELS ]]; then
    cmake_args+=("-DSIM2REAL_UNITREE_MODELS=$SIM2REAL_UNITREE_MODELS")
  else
    cmake_args+=(-USIM2REAL_UNITREE_MODELS)
  fi
  cmake_args+=("-DSIM2REAL_UNITREE_VOICE=${SIM2REAL_UNITREE_VOICE:-ON}"
    "-DSIM2REAL_UNITREE_TEMPERATURE=${SIM2REAL_UNITREE_TEMPERATURE:-ON}")
  if [[ -n "${UNITREE_SDK_ROOT:-}" ]]; then cmake_args+=("-DUNITREE_SDK_ROOT=$UNITREE_SDK_ROOT"); fi
fi
if [[ "$profile" == hand || "$profile" == platform || "$profile" == full ]]; then
  if [[ -n "${BRAINCO_SDK_ROOT:-}" ]]; then
    cmake_args+=("-DBRAINCO_SDK_ROOT=$BRAINCO_SDK_ROOT" -DBUILD_REVO2=ON)
  else
    cmake_args+=(-DBUILD_REVO2=OFF)
  fi
fi
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
export MAKEFLAGS="${MAKEFLAGS:--j$CMAKE_BUILD_PARALLEL_LEVEL}"
# Recheck optional SDKs and model bundles added since the last build.
run .venv/bin/colcon build --cmake-force-configure --base-paths src --packages-up-to "${packages[@]}" \
  --parallel-workers "${SIM2REAL_BUILD_WORKERS:-2}" --cmake-args "${cmake_args[@]}"
if ! "$dry_run"; then echo 'Build complete. Run source .env from the checkout root.'; fi
