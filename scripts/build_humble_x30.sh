#!/usr/bin/env bash
set -eo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_TYPE="${BUILD_TYPE:-RelWithDebInfo}"

source_setup() {
  set +u
  # ROS 2 and colcon setup files read optional trace variables when sourcing.
  source "$1"
  set -u
}

source_setup /opt/ros/humble/setup.bash
set -u
cd "${WORKSPACE}"

for required_path in hpp-fcl pinocchio ocs2_robotic_assets/resources/x30; do
  if [[ ! -e "${required_path}" ]]; then
    echo "Missing required workspace path: ${required_path}" >&2
    exit 1
  fi
done

# The original vendor X30 package is ROS1/catkin. OCS2 uses the converted copy
# under ocs2_robotic_assets, so the vendor package must not enter colcon.
touch urdf/x30_urdf/COLCON_IGNORE
touch urdf/x30_urdf/CATKIN_IGNORE

echo "[1/3] Building rigid-body dependencies"
colcon build \
  --packages-select hpp-fcl pinocchio \
  --cmake-args -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
               -DBUILD_TESTING=OFF \
               -DBUILD_PYTHON_INTERFACE=OFF

source_setup install/setup.bash

echo "[2/3] Building OCS2 X30 dependencies"
colcon build \
  --packages-up-to ocs2_legged_robot \
  --packages-skip hpp-fcl pinocchio \
  --cmake-args -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
               -DBUILD_TESTING=OFF

source_setup install/setup.bash

echo "[3/3] Building X30 RViz controller and AMP recorder"
colcon build \
  --packages-select ocs2_legged_robot_ros \
  --cmake-args -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
               -DBUILD_TESTING=OFF

echo
echo "Build complete."
echo "Run: source ${WORKSPACE}/install/setup.bash"
echo "Then: ros2 launch ocs2_legged_robot_ros legged_robot_x30_sqp.launch.py"

