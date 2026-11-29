#!/usr/bin/env bash
# Source from either a login shell or a systemd service. Paths refer to this
# immutable installation even when the user started from its "current" link.
nuc_root=$(cd -- "$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")" && pwd -P)
export D1MAX_PROJECT_ROOT="$nuc_root/platform"
export D1MAX_VENDOR_ROOT="$D1MAX_PROJECT_ROOT"
export D1MAX_APP_ROOT="$D1MAX_PROJECT_ROOT/d1max_ros2"
export D1MAX_NAV_ROOT="$nuc_root/nav_ws"
export D1MAX_REMOTE_ROOT="$nuc_root/sdk_remote"
export D1MAX_MAPS_ROOT="$D1MAX_NAV_ROOT/maps"
export D1MAX_MAP_MANAGER_PYTHON="$D1MAX_APP_ROOT/map_manager/.venv/bin/python"
export D1MAX_MAP_MANAGER_DATA="$D1MAX_APP_ROOT/map_manager/data"
export D1MAX_ROS2_ENV="$D1MAX_APP_ROOT/d1max_ros2_env.sh"
export D1MAX_RMW_PREFIX="$D1MAX_APP_ROOT/local/opt/ros/humble"
export D1MAX_SDK_VENDOR_ROOT="$D1MAX_APP_ROOT/sdk_bridge_ws/src/d1max_sdk_bridge/vendor/robot_sdk"
export D1MAX_SDK_ROOT="$D1MAX_SDK_VENDOR_ROOT"
export LIVOX_SDK2_PREFIX="$nuc_root/vendor/livox-sdk2"
export D1MAX_FAST_GICP_PREFIX=/opt/ros/humble
export D1MAX_GTSAM_PREFIX=/opt/ros/humble
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
unset nuc_root
