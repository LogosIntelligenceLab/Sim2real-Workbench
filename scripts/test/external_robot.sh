#!/usr/bin/env bash
# Build in a separate prefix. Exercise only the bundled in-memory RobotIO and MuJoCo.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$root"
export SIM2REAL_INSTANCE_INTERFACE=lo SIM2REAL_ROBOT_INTERFACE=lo SIM2REAL_ROBOT=demo_bot ROS_DOMAIN_ID=193 SIM2REAL_SIM_PRESET=0
source .env
unset CYCLONEDDS_URI SIM2REAL_HAND SIM2REAL_WBC_CONFIG SIM2REAL_REFERENCE_CONFIG SIM2REAL_RETARGET_CONFIG SIM2REAL_PLANNER_CONFIG SIM2REAL_VLA_CONFIG
export ROS_LOCALHOST_ONLY=1
demo="$root/out/demo_bot"
mkdir -p "$demo"
.venv/bin/colcon --log-base "$demo/log" build \
  --cmake-force-configure --base-paths src/hardware/examples/demo_bot src/hardware/hand/examples/two_axis \
  --build-base "$demo/build" --install-base "$demo/install" --cmake-args \
  "-DPython3_EXECUTABLE=$root/.venv/bin/python" "-DDEMO_ONNX_PYTHON:FILEPATH=${DEMO_ONNX_PYTHON:-}"
source "$demo/install/local_setup.bash"
prefix="$demo/install/demo_bot"
config_dir="$(python3 scripts/robot.py describe demo_bot --field config_dir)"
[[ "$config_dir" == "$prefix/share/demo_bot/configs" ]]
.venv/bin/python scripts/runtime.py --config "$config_dir/robot.yaml" --dry-run workbench
expected="$prefix/share/demo_bot/wbc.yaml"
[[ "$(python3 scripts/robot.py describe demo_bot --field wbc_config)" == "$expected" ]]
startup_driver="$(python3 scripts/robot.py describe demo_bot --hand two_axis --field startup_driver)"
[[ -z "$startup_driver" ]]
"$prefix/lib/demo_bot/demo_probe"
.venv/bin/python docs/skills/sim2real/scripts/inspect_setup.py --robot demo_bot --hand two_axis --preflight simulator
"$root/install/robot_planner/lib/robot_planner/planner_check"
[[ "$(python3 scripts/robot.py describe demo_bot --hand two_axis --field hand_driver)" == two_axis ]]
cat > "$demo/hand.yaml" <<'HAND'
robot: demo_bot
hand_id: two_axis
namespace: ""
name: left_hand
driver: two_axis
driver_config: {label: bench}
rate_hz: 100
command_timeout_s: 0.3
HAND
"$root/install/robot_hand/lib/robot_hand/hand_node" --config "$demo/hand.yaml" --check-driver
.venv/bin/python scripts/test/external_temperature.py
.venv/bin/python src/control/wbc/test/driver_integration_test.py
timeout 40 .venv/bin/python src/data/recorder/test/hand_integration.py
.venv/bin/python src/control/wbc/test/inline_policy_test.py --workbench
.venv/bin/python src/motion/reference/test/external_robot_test.py
.venv/bin/python src/simulation/simulator/test/external_robot_test.py
"$root/install/robot_retarget/lib/robot_retarget/retarget_node" --robot demo_bot --check
for mode in retarget planner vla; do
  "$root/install/robot_workbench/lib/robot_workbench/workbench" \
    --state-dir "$demo/state-$mode" --target simulator --assembly demo_bot \
    --reference-mode "$mode" --preflight --json
done
for mode in retarget vla; do
  "$root/install/robot_workbench/lib/robot_workbench/workbench" \
    --state-dir "$demo/state-hand-$mode" --target simulator --robot demo_bot --hand two_axis \
    --reference-mode "$mode" --preflight --json
done
