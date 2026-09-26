#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE="${FIREFIGHTING_BASE:-$HOME/firefighting_uav}"

LIVOX_WS="$BASE/livox_ws"
AUTONOMY_WS="$BASE/autonomy_ws"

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
    echo "Install ROS 2 first, then rerun this script."
    exit 1
fi

echo "[INFO] ROS_DISTRO=$ROS_DISTRO"

source "/opt/ros/$ROS_DISTRO/setup.bash"

# ------------------------------------------------------------
# Basic dependencies
# ------------------------------------------------------------

sudo apt update

sudo apt install -y \
    git \
    cmake \
    build-essential \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-vcstool \
    libeigen3-dev \
    libpcl-dev

sudo rosdep init 2>/dev/null || true
rosdep update

# ------------------------------------------------------------
# Workspaces
# ------------------------------------------------------------

mkdir -p \
    "$LIVOX_WS/src" \
    "$AUTONOMY_WS/src"

echo "[INFO] Importing pinned Livox sources..."

vcs import \
    --skip-existing \
    "$LIVOX_WS/src" \
    < "$ROOT/third_party/livox.repos"

echo "[INFO] Importing pinned autonomy sources..."

vcs import \
    --skip-existing \
    "$AUTONOMY_WS/src" \
    < "$ROOT/third_party/autonomy.repos"

# ------------------------------------------------------------
# Submodules
# ------------------------------------------------------------

if [[ -d "$AUTONOMY_WS/src/FAST_LIO_ROS2/.git" ]]; then
    git -C "$AUTONOMY_WS/src/FAST_LIO_ROS2" \
        submodule update --init --recursive
fi

# ------------------------------------------------------------
# Build/install Livox-SDK2
# ------------------------------------------------------------

SDK="$LIVOX_WS/src/Livox-SDK2"

echo "[INFO] Installing Livox-SDK2..."

cmake \
    -S "$SDK" \
    -B "$SDK/build" \
    -DCMAKE_BUILD_TYPE=Release

cmake --build \
    "$SDK/build" \
    -j"$(nproc)"

sudo cmake --install "$SDK/build"
sudo ldconfig

# ------------------------------------------------------------
# Prepare Livox ROS2 package for rosdep
# ------------------------------------------------------------

DRIVER="$LIVOX_WS/src/livox_ros_driver2"

cp -f \
    "$DRIVER/package_ROS2.xml" \
    "$DRIVER/package.xml"

# ------------------------------------------------------------
# Apply our EGO changes
# ------------------------------------------------------------

EGO="$AUTONOMY_WS/src/ego-planner-swarm"
PATCH="$ROOT/patches/ego_planner_jazzy_changes.patch"

if [[ -f "$PATCH" ]]; then

    if git -C "$EGO" apply --reverse --check "$PATCH" >/dev/null 2>&1; then
        echo "[INFO] EGO patch already applied."

    elif git -C "$EGO" apply --check "$PATCH" >/dev/null 2>&1; then
        echo "[INFO] Applying firefighting UAV EGO patch..."
        git -C "$EGO" apply "$PATCH"

    else
        echo "[ERROR] EGO patch does not apply cleanly."
        exit 1
    fi
else
    echo "[WARNING] EGO patch not found: $PATCH"
fi

# ------------------------------------------------------------
# Micro XRCE-DDS Agent
#
# PX4/ROS2 compatibility:
#   Humble -> v2.4.2
#   Jazzy  -> v2.4.3
# ------------------------------------------------------------

if [[ "$ROS_DISTRO" == "humble" ]]; then
    XRCE_TAG="v2.4.2"
else
    XRCE_TAG="v2.4.3"
fi

XRCE_SRC="$BASE/Micro-XRCE-DDS-Agent"

echo "[INFO] Installing MicroXRCEAgent $XRCE_TAG..."

if [[ ! -d "$XRCE_SRC/.git" ]]; then
    git clone \
        --branch "$XRCE_TAG" \
        --depth 1 \
        https://github.com/eProsima/Micro-XRCE-DDS-Agent.git \
        "$XRCE_SRC"
else
    git -C "$XRCE_SRC" fetch --tags
    git -C "$XRCE_SRC" checkout "$XRCE_TAG"
fi

cmake \
    -S "$XRCE_SRC" \
    -B "$XRCE_SRC/build" \
    -DCMAKE_BUILD_TYPE=Release

cmake --build \
    "$XRCE_SRC/build" \
    -j"$(nproc)"

sudo cmake --install "$XRCE_SRC/build"
sudo ldconfig

if ! command -v MicroXRCEAgent >/dev/null 2>&1; then
    echo "[ERROR] MicroXRCEAgent installation failed."
    exit 1
fi

echo "[INFO] MicroXRCEAgent ready."

# ------------------------------------------------------------
# ROS dependencies
# ------------------------------------------------------------

echo "[INFO] Installing ROS package dependencies..."

rosdep install \
    --from-paths \
    "$LIVOX_WS/src/livox_ros_driver2" \
    "$AUTONOMY_WS/src" \
    --ignore-src \
    -r \
    -y

echo
echo "============================================"
echo " Bootstrap complete"
echo " ROS       : $ROS_DISTRO"
echo " Livox WS  : $LIVOX_WS"
echo " Autonomy  : $AUTONOMY_WS"
echo "============================================"
echo
echo "Next:"
echo "  ./scripts/build_onboard.sh"
