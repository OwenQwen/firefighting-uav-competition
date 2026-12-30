#!/usr/bin/env bash
# Source in each terminal. Do not install packages from a diagnostic command.
_uav_load() {
    local root distro setup ws
    root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P) || return 1
    if [[ -s "$root/.uav/distro" ]]; then
        distro=$(<"$root/.uav/distro")
    else
        distro=${ROS_DISTRO:-jazzy}
    fi
    if [[ ! "$distro" =~ ^(jazzy|humble)$ || ${ROS_DISTRO:-$distro} != "$distro" ]]; then
        echo "ROS distribution mismatch. Use a clean shell." >&2
        return 1
    fi
    for ws in "/opt/ros/$distro" "$root"/{ros2_ws,ego_ws,bridge_ws,control_ws}/install; do
        setup="$ws/setup.bash"
        if [[ ! -r "$setup" ]]; then
            echo "Missing $setup. Run bash $root/scripts/setup.sh" >&2
            return 1
        fi
        source "$setup" || return 1
    done
    export PATH="$root/.uav/bin:$PATH"
    export FIRE_UAV_ROOT="$root"
}
_uav_load || return 1
unset -f _uav_load
