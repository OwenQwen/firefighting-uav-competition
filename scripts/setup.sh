#!/usr/bin/env bash
# Install and build only. This script must never launch flight processes.
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
cd "$root"
source scripts/bootstrap.bash
mode=sitl
dry=false
jobs=${UAV_JOBS:-2}
[[ $jobs =~ ^[1-9][0-9]*$ ]] || die "UAV_JOBS must be a positive integer."
for arg in "$@"; do
    case "$arg" in
        --core) mode=core ;;
        --dry-run) dry=true ;;
        --ubuntu=*) preview=${arg#*=} ;;
        -h|--help) echo "Usage: $0 [--core] [--dry-run [--ubuntu=22.04|24.04]]"; exit 0 ;;
        *) die "Unknown option: $arg" ;;
    esac
done
if [[ -n ${preview:-} ]]; then
    "$dry" || die "--ubuntu is only valid with --dry-run"
    select_platform ubuntu "$preview"
else
    source /etc/os-release
    select_platform "$ID" "$VERSION_ID"
fi
echo "Ubuntu $codename / ROS 2 $distro / $mode / jobs=$jobs"
if [[ $mode == sitl ]]; then
    echo "Gazebo Harmonic + $gz_bridge, PX4 SITL, MicroXRCEAgent"
fi
echo "px4_msgs -> EGO Planner ($distro patch) -> fire_sim_bridge -> control_ws"
"$dry" && exit 0
[[ $root != *[[:space:]]* && $root != *:* ]] || die "Use a path without spaces or colons."
[[ -z ${VIRTUAL_ENV:-} && -z ${CONDA_PREFIX:-} ]] || die "Deactivate conda/venv before setup."
state="$root/.uav"
mkdir -p "$state"
if [[ -f "$state/distro" && $(<"$state/distro") != "$distro" ]]; then
    die "Use a separate checkout for each ROS distribution."
fi
echo "$distro" > "$state/distro"
tmp=$(mktemp -d)
trap 'rm -f -- "$tmp/ros2.deb" "$tmp/osrf.gpg" "$tmp/gazebo.list"; rmdir "$tmp"' EXIT
export CMAKE_BUILD_PARALLEL_LEVEL="$jobs"
extra_packages=(libpcl-dev libeigen3-dev libarmadillo-dev "ros-$distro-rviz2" procps)
install_system
source "/opt/ros/$distro/setup.bash"
checkout ros2_ws/src/px4_msgs dependencies.repos px4_msgs
ego=ego_ws/src/ego-planner-swarm
checkout "$ego" dependencies.repos ego-planner-swarm
patch="$root/patches/ego_planner_jazzy_changes.patch"
# Humble uses cv_bridge.h. Keep the upstream includes on this distribution.
filters=()
if [[ "$distro" == humble ]]; then
    filters=(--exclude='*/drone_detector.h' --exclude='*/grid_map.h' --exclude='*/pcl_render_node.cpp')
fi
apply=(git -C "$ego" apply --whitespace=nowarn "${filters[@]}")
if "${apply[@]}" --reverse --check "$patch" 2>/dev/null; then
    echo "EGO patch already applied."
else
    "${apply[@]}" --check "$patch" || die "Unexpected EGO changes. Check the working tree."
    "${apply[@]}" "$patch"
fi
resolve_ros ros2_ws/src ego_ws/src bridge_ws/src control_ws/src
build_ws "$root/ros2_ws"
build_ws "$root/ego_ws" --packages-up-to ego_planner
build_ws "$root/bridge_ws"
build_ws "$root/control_ws"
ros2 pkg prefix ego_planner
ros2 pkg prefix ego_px4_adapter
if [[ "$mode" == sitl ]]; then
    px4="$root/px4/PX4-Autopilot"
    agent="$root/agent"
    install_sitl
    ros2 pkg prefix ros_gz_bridge
fi
echo "Ready. In the repository root: source scripts/env.sh"
