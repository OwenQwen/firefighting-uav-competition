#!/usr/bin/env bash
# Restart after a clean shutdown. Never signal unrelated processes by name.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
check_idle() {
    command -v pgrep >/dev/null || { echo "Missing procps." >&2; exit 2; }
    local pattern='(^|/|[[:space:]])(px4|MicroXRCEAgent|micro-xrce-dds-agent|local_mission|preset_mission|px4_hover_test|ego_px4_follower|ego_planner_node|fire_sim_bridge|gz sim|ros2 launch fire_sim_bringup)([[:space:]]|$)'
    if pgrep -f -- "$pattern" >/dev/null; then
        echo "Active simulation or controller detected. Stop it in its own terminal first." >&2
        exit 1
    else
        [[ $? == 1 ]] || exit 2
    fi
}
if [[ ! -f control_ws/install/setup.bash || ! -x .uav/bin/MicroXRCEAgent ||
      ! -x px4/PX4-Autopilot/build/px4_sitl_default/bin/px4 ]]; then
    if command -v pgrep >/dev/null; then check_idle; fi
    bash scripts/setup.sh
fi
source scripts/env.sh
check_idle
exec ros2 launch fire_sim_bringup fire_sim_bringup.launch.py adapter:=false
