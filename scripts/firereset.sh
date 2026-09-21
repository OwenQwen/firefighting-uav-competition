#!/usr/bin/env bash

echo "========================================"
echo " FIRE UAV RESET"
echo "========================================"

echo "[1/3] Stopping mission/control nodes..."

pkill -TERM -f 'preset_mission' 2>/dev/null || true
pkill -TERM -f 'px4_hover_test' 2>/dev/null || true
pkill -TERM -f 'ego_px4_adapter' 2>/dev/null || true

echo "[2/3] Stopping simulation stack..."

pkill -TERM -f 'ros2 launch fire_sim_bringup' 2>/dev/null || true
pkill -TERM -f 'ego_planner_node' 2>/dev/null || true
pkill -TERM -f 'traj_server' 2>/dev/null || true
pkill -TERM -f 'fire_sim_bridge' 2>/dev/null || true
pkill -TERM -f 'ros_gz_bridge' 2>/dev/null || true
pkill -TERM -f 'parameter_bridge' 2>/dev/null || true
pkill -TERM -f 'rviz2' 2>/dev/null || true
pkill -TERM -f 'gz sim' 2>/dev/null || true

pkill -TERM -x px4 2>/dev/null || true
pkill -TERM -x MicroXRCEAgent 2>/dev/null || true
pkill -TERM -x micro-xrce-dds-agent 2>/dev/null || true

sleep 2

# 清理少量可能没响应 SIGTERM 的残留
pkill -KILL -f 'preset_mission' 2>/dev/null || true
pkill -KILL -f 'ego_planner_node' 2>/dev/null || true
pkill -KILL -f 'traj_server' 2>/dev/null || true
pkill -KILL -f 'fire_sim_bridge' 2>/dev/null || true
pkill -KILL -f 'parameter_bridge' 2>/dev/null || true
pkill -KILL -f 'gz sim' 2>/dev/null || true
pkill -KILL -x px4 2>/dev/null || true

echo "[3/3] Starting clean simulation..."

source /opt/ros/jazzy/setup.bash
source "$HOME/firefighting_uav/ego_ws/install/setup.bash"
source "$HOME/firefighting_uav/bridge_ws/install/setup.bash"
source "$HOME/firefighting_uav/control_ws/install/setup.bash"

echo
echo "Simulation will start with adapter DISABLED."
echo "Do not start a mission until firecheck says READY."
echo

exec ros2 launch \
    fire_sim_bringup \
    fire_sim_bringup.launch.py \
    adapter:=false
