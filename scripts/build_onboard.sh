#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE="${FIREFIGHTING_BASE:-$HOME/firefighting_uav}"

LIVOX_WS="$BASE/livox_ws"
AUTONOMY_WS="$BASE/autonomy_ws"
CONTROL_WS="$ROOT/control_ws"

# ------------------------------------------------------------
# Detect ROS
# ------------------------------------------------------------

if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
    :
elif [[ -f /opt/ros/humble/setup.bash ]]; then
    ROS_DISTRO=humble
elif [[ -f /opt/ros/jazzy/setup.bash ]]; then
    ROS_DISTRO=jazzy
else
    echo "[ERROR] ROS 2 Humble/Jazzy not found."
    exit 1
fi

source "/opt/ros/$ROS_DISTRO/setup.bash"

# ------------------------------------------------------------
# 1. Livox ROS driver
#
# Official build.sh prepares ROS2 package.xml + launch and then
# builds the dedicated Livox workspace.
# ------------------------------------------------------------

echo
echo "========== [1/3] Livox =========="

cd "$LIVOX_WS/src/livox_ros_driver2"

./build.sh "$ROS_DISTRO"

source "$LIVOX_WS/install/setup.bash"

# ------------------------------------------------------------
# 2. FAST-LIO + EGO + px4_msgs
# ------------------------------------------------------------

echo
echo "========== [2/3] Autonomy =========="

cd "$AUTONOMY_WS"

colcon build \
    --symlink-install

source "$AUTONOMY_WS/install/setup.bash"

# ------------------------------------------------------------
# 3. Our project packages
# ------------------------------------------------------------

echo
echo "========== [3/3] Firefighting UAV =========="

cd "$CONTROL_WS"

colcon build \
    --symlink-install

echo
echo "============================================"
echo " Build complete"
echo "============================================"
echo
echo "Runtime source order:"
echo "  source /opt/ros/$ROS_DISTRO/setup.bash"
echo "  source $LIVOX_WS/install/setup.bash"
echo "  source $AUTONOMY_WS/install/setup.bash"
echo "  source $CONTROL_WS/install/setup.bash"
