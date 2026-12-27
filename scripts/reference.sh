#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# The caller can isolate Reference in a separate ROS domain.
reference_ros_env=()
for key in ROS_DOMAIN_ID ROS_LOCALHOST_ONLY CYCLONEDDS_URI; do
  if [[ -v $key ]]; then reference_ros_env+=("$key=${!key}"); fi
done
if [[ ${ROS_LOCALHOST_ONLY:-0} == 1 && ! -v CYCLONEDDS_URI ]]; then
  reference_ros_env+=("CYCLONEDDS_URI=")
fi
hand_id=""
body_only=false
forwarded=()
worker_config=""
check=false
while (($#)); do
  case $1 in
    --python-worker)
      if [[ -z ${2:-} ]]; then echo 'Missing --python-worker configuration' >&2; exit 2; fi
      worker_config=$2; shift 2; continue ;;
    --hand)
      [[ $# -ge 2 && -n "$2" && "$2" != --* && -z "$hand_id" ]] || { echo 'Expected one hand ID' >&2; exit 2; }
      hand_id=$2; shift 2; continue ;;
    --body-only) body_only=true; shift; continue ;;
    --robot)
      [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || { echo 'Missing robot ID' >&2; exit 2; }
      export SIM2REAL_ROBOT="$2" ;;
    --check) check=true ;;
  esac
  forwarded+=("$1")
  shift
done

source "$root/.env"
for value in "${reference_ros_env[@]}"; do export "$value"; done
if [[ -z ${CYCLONEDDS_URI:-} ]]; then unset CYCLONEDDS_URI; fi

export ROBOT_RETARGET_CHECKPOINT_ROOT="${ROBOT_RETARGET_CHECKPOINT_ROOT:-$root/checkpoints}"
install_root="${SIM2REAL_INSTALL_ROOT:-$root/install}"
bin_dir="$install_root/robot_reference/lib/robot_reference"
if [[ ${#forwarded[@]} -eq 1 && ${forwarded[0]} == --describe ]]; then exec "$bin_dir/reference_node" --describe; fi

robot="${SIM2REAL_ROBOT:-$_sim2real_legacy_robot}"
if "$body_only"; then
  [[ -z "$hand_id" || "$hand_id" == none ]] || { echo 'Conflicting hand selection' >&2; exit 2; }
  hand_id=none
fi
hand_id="${hand_id:-${SIM2REAL_HAND:-}}"
lookup=()
if [[ -n "$hand_id" ]]; then lookup=(--hand "$hand_id"); fi
fields="$(python3 "$root/scripts/robot.py" describe "$robot" "${lookup[@]}" --fields reference_config hand_id planner_config vla_config config_dir)"
mapfile -t profile <<< "$fields"
config="${profile[0]}"
robot_dir="${profile[4]}"
args=(--config "${SIM2REAL_REFERENCE_CONFIG:-${config:-$robot_dir/reference.yaml}}")
if [[ -z "${profile[1]}" ]]; then args+=(--body-only); else args+=(--hand "${profile[1]}"); fi
planner_config="${SIM2REAL_PLANNER_CONFIG:-${profile[2]}}"
vla_config="${SIM2REAL_VLA_CONFIG:-${profile[3]}}"
if [[ -n "$planner_config" ]]; then args+=(--planner-config "$planner_config"); fi
if [[ -n "$vla_config" ]]; then
  args+=(--vla-config "$vla_config")
else
  export SIM2REAL_INFERENCE_DIR="$root/configs/local/$robot/inference"
fi

args+=("${forwarded[@]}")

if [[ -n $worker_config && ! -f "$bin_dir/reference_worker" ]]; then
  echo 'Python backend unavailable. Rebuild Reference with SIM2REAL_WITH_PYTHON_BACKEND=1.' >&2
  exit 2
fi
if $check; then exec "$bin_dir/reference_node" "${args[@]}"; fi

if [[ -n $worker_config ]]; then
  helper=("$root/.venv/bin/python" "$bin_dir/reference_worker" --config "$worker_config")
else
  exec "$bin_dir/reference_node" "${args[@]}"
fi

reference_cleanup() {
  kill "$helper_pid" ${reference_pid:+"$reference_pid"} 2>/dev/null || true
  for attempt in {1..20}; do
    if ! kill -0 "$helper_pid" 2>/dev/null; then break; fi
    sleep 0.1
  done
  kill -KILL "$helper_pid" 2>/dev/null || true
  wait 2>/dev/null || true
}
"${helper[@]}" &
helper_pid=$!
reference_pid=""
trap reference_cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$bin_dir/reference_node" "${args[@]}" &
reference_pid=$!
# Worker failures leave the reference publisher in its native hold mode.
wait "$reference_pid"
