# Source from a fresh terminal: source deployment/local/env/activate.sh
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "Use: source deployment/local/env/activate.sh" >&2
  exit 2
fi
if [[ -n "${CONDA_PREFIX:-}" || ( -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != jazzy ) ]]; then
  echo "Use a fresh terminal without a Conda or another ROS environment activated." >&2
  return 2
fi
if [[ ! -f /opt/ros/jazzy/lib/librmw_cyclonedds_cpp.so ]]; then
  echo "Install first: sudo apt install ros-jazzy-rmw-cyclonedds-cpp" >&2
  return 2
fi
source /opt/ros/jazzy/setup.bash || return
export GS_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
export ROS_DISTRO=jazzy
export ROS_DOMAIN_ID=42
# Keep Gazebo discovery separate from other simulations using its default partition.
export GZ_PARTITION="${GZ_PARTITION:-3dgs-slam-${HOSTNAME}-${UID}}"
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$GS_PROJECT_ROOT/deployment/shared/config/cyclonedds.xml"
# Discovery is controlled by the shared CycloneDDS XML on both nodes and bridge.
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
export TOKIO_WORKER_THREADS=2
