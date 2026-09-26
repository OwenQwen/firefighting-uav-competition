#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE="${FIREFIGHTING_BASE:-$HOME/firefighting_uav}"

LIVOX_WS="$BASE/livox_ws"
AUTONOMY_WS="$BASE/autonomy_ws"
CONTROL_WS="$ROOT/control_ws"

PX4_SERIAL="${PX4_SERIAL:-/dev/ttyTHS1}"
PX4_BAUD="${PX4_BAUD:-921600}"

LOG_DIR="$BASE/logs"
mkdir -p "$LOG_DIR"

# ------------------------------------------------------------
# ROS
# ------------------------------------------------------------

if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
    :
elif [[ -f /opt/ros/humble/setup.bash ]]; then
    ROS_DISTRO=humble
elif [[ -f /opt/ros/jazzy/setup.bash ]]; then
    ROS_DISTRO=jazzy
else
    echo "[ERROR] ROS 2 not found."
    exit 1
fi

source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$LIVOX_WS/install/setup.bash"
source "$AUTONOMY_WS/install/setup.bash"
source "$CONTROL_WS/install/setup.bash"

# ------------------------------------------------------------
# Hardware prerequisites
# ------------------------------------------------------------

if ! command -v MicroXRCEAgent >/dev/null 2>&1; then
    echo "[ERROR] MicroXRCEAgent not installed."
    echo "Run ./scripts/bootstrap_onboard.sh first."
    exit 1
fi

if [[ ! -e "$PX4_SERIAL" ]]; then
    echo "[ERROR] PX4 serial device not found: $PX4_SERIAL"
    exit 1
fi

# ------------------------------------------------------------
# Cleanup
# ------------------------------------------------------------

XRCE_PID=""
LIVOX_PID=""

cleanup() {
    echo
    echo "[INFO] Stopping onboard stack..."

    [[ -n "$LIVOX_PID" ]] && kill "$LIVOX_PID" 2>/dev/null || true
    [[ -n "$XRCE_PID" ]] && kill "$XRCE_PID" 2>/dev/null || true

    wait 2>/dev/null || true
}

trap cleanup EXIT INT TERM

# ------------------------------------------------------------
# 1. PX4 <-> ROS2
# ------------------------------------------------------------

echo "[1/3] Starting MicroXRCEAgent..."

MicroXRCEAgent serial \
    --dev "$PX4_SERIAL" \
    -b "$PX4_BAUD" \
    > "$LOG_DIR/micro_xrce_agent.log" 2>&1 &

XRCE_PID=$!

sleep 1

# ------------------------------------------------------------
# 2. Livox Mid360
# ------------------------------------------------------------

echo "[2/3] Starting Livox Mid360..."

ros2 launch \
    firefighting_bringup \
    livox_mid360.launch.py \
    > "$LOG_DIR/livox_mid360.log" 2>&1 &

LIVOX_PID=$!

sleep 2

# ------------------------------------------------------------
# 3. Autonomous stack
#
# onboard.launch.py:
#
# FAST-LIO
#    |
#    +--> lio_px4_bridge --> PX4 EKF2
#    |
#    +--> ego_odom_relay
#    +--> ego_cloud_relay
#                |
#                v
#               EGO
#                |
#           traj_server
#                |
#        ego_px4_follower
#
# IMPORTANT:
# follower starts in IDLE.
# This script NEVER arms or launches the aircraft.
# ------------------------------------------------------------

echo "[3/3] Starting firefighting autonomy stack..."

echo
echo "============================================"
echo " Onboard stack running"
echo "============================================"
echo " PX4 serial : $PX4_SERIAL"
echo " PX4 baud   : $PX4_BAUD"
echo
echo "Follower remains IDLE until explicitly:"
echo
echo "  ros2 service call /ego_px4_follower/start \\"
echo "    std_srvs/srv/Trigger '{}'"
echo
echo "============================================"
echo

ros2 launch \
    firefighting_bringup \
    onboard.launch.py
