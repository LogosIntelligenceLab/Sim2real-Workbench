# Source after ROS setup in both the workspace and the standalone XR service.
export SIM2REAL_ROBOT_INTERFACE="${SIM2REAL_ROBOT_INTERFACE:-robot0}"
if [[ ! "$SIM2REAL_ROBOT_INTERFACE" =~ ^[a-zA-Z0-9_.:-]+$ ]]; then
  echo "Invalid ROS network interface: $SIM2REAL_ROBOT_INTERFACE" >&2
  return 2
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# Business publishers use multicast only for participant discovery. A recorder
# reading raw LowState can join the existing hardware multicast group.
_sim2real_dds_uri() {
  printf '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="%s"/></Interfaces><AllowMulticast>%s</AllowMulticast></General></Domain></CycloneDDS>' \
    "$SIM2REAL_ROBOT_INTERFACE" "$1"
}
export SIM2REAL_ROS_CYCLONEDDS_URI="$(_sim2real_dds_uri spdp)"
export SIM2REAL_HARDWARE_CYCLONEDDS_URI="$(_sim2real_dds_uri true)"
unset -f _sim2real_dds_uri
export CYCLONEDDS_URI="$SIM2REAL_ROS_CYCLONEDDS_URI"
unset ROS_NAMESPACE
