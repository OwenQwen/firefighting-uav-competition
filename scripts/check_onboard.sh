#!/usr/bin/env bash
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE="${FIREFIGHTING_BASE:-$HOME/firefighting_uav}"

LIVOX_WS="$BASE/livox_ws"
AUTONOMY_WS="$BASE/autonomy_ws"
CONTROL_WS="$ROOT/control_ws"

FAIL=0

# ------------------------------------------------------------
# ROS environment
# ------------------------------------------------------------

if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
    :
elif [[ -f /opt/ros/humble/setup.bash ]]; then
    ROS_DISTRO=humble
elif [[ -f /opt/ros/jazzy/setup.bash ]]; then
    ROS_DISTRO=jazzy
else
    echo "[FAIL] ROS 2"
    exit 1
fi

source "/opt/ros/$ROS_DISTRO/setup.bash"

[[ -f "$LIVOX_WS/install/setup.bash" ]] && \
    source "$LIVOX_WS/install/setup.bash"

[[ -f "$AUTONOMY_WS/install/setup.bash" ]] && \
    source "$AUTONOMY_WS/install/setup.bash"

[[ -f "$CONTROL_WS/install/setup.bash" ]] && \
    source "$CONTROL_WS/install/setup.bash"

TOPICS="$(ros2 topic list 2>/dev/null || true)"
SERVICES="$(ros2 service list 2>/dev/null || true)"

check_topic() {
    local topic="$1"

    if grep -qx "$topic" <<< "$TOPICS"; then
        printf "[ OK ] %s\n" "$topic"
    else
        printf "[FAIL] %s\n" "$topic"
        FAIL=1
    fi
}

check_service() {
    local service="$1"

    if grep -qx "$service" <<< "$SERVICES"; then
        printf "[ OK ] %s\n" "$service"
    else
        printf "[FAIL] %s\n" "$service"
        FAIL=1
    fi
}

echo
echo "========== Firefighting UAV onboard check =========="
echo

echo "--- Mid360 ---"
check_topic "/livox/lidar"
check_topic "/livox/imu"

echo
echo "--- FAST-LIO ---"
check_topic "/Odometry"
check_topic "/cloud_registered"

echo
echo "--- PX4 DDS ---"
check_topic "/fmu/out/vehicle_local_position"
check_topic "/fmu/out/vehicle_status_v1"

echo
echo "--- EGO input contract ---"
check_topic "/drone_0_visual_slam/odom"
check_topic "/drone_0_pcl_render_node/cloud"

echo
echo "--- EGO output ---"
check_topic "/drone_0_planning/pos_cmd"

echo
echo "--- Follower ---"
check_service "/ego_px4_follower/start"
check_service "/ego_px4_follower/abort"

echo

if [[ "$FAIL" -eq 0 ]]; then
    echo "============================================"
    echo " PASS: software interface chain is complete"
    echo "============================================"

    if command -v firecheck >/dev/null 2>&1; then
        echo
        echo "Running flight-readiness check:"
        firecheck
    fi

    exit 0
else
    echo "============================================"
    echo " FAIL: onboard chain is incomplete"
    echo "============================================"
    exit 1
fi
