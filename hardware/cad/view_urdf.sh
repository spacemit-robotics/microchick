#!/usr/bin/env bash
# rviz2 preview of the URDF with the 4-bar animated (crouch <-> extended)
cd "$(dirname "$0")/../.." || exit 1
ROOT=$(pwd)
set +u
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash || exit 1
prefix="$ROOT/build/ros_prefix"
mkdir -p "$prefix/share/ament_index/resource_index/packages"
touch "$prefix/share/ament_index/resource_index/packages/chick_description"
ln -sfn "$ROOT/resources" "$prefix/share/chick_description"
export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-57}
trap 'kill "${rsp_pid:-}" "${legs_pid:-}" 2>/dev/null || true' EXIT
python3 - <<'PYY'
import yaml
u = open("resources/urdf/chick.urdf").read()
yaml.safe_dump({"robot_state_publisher": {"ros__parameters": {"robot_description": u}}},
               open("build/rsp_params.yaml", "w"), width=1 << 30)
PYY
ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file build/rsp_params.yaml &
rsp_pid=$!
python3 hardware/cad/leg_states.py &
legs_pid=$!
rviz2 -d resources/rviz/chick.rviz
