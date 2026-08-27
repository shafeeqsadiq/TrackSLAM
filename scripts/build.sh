#!/usr/bin/env bash
# Build script for target_follower_ws

set -e

# Determine directory of this script
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" &> /dev/null && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"

cd "$WS_DIR"

echo "========================================================="
echo " Building Dynamic Target Tracker & Follower Robot Stack "
echo "========================================================="

# Source Underlay ROS 2 environment
if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
    echo "[INFO] Sourced ROS 2 Humble"
elif [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
    echo "[INFO] Sourced ROS 2 Jazzy"
elif [ -f "/opt/ros/iron/setup.bash" ]; then
    source /opt/ros/iron/setup.bash
    echo "[INFO] Sourced ROS 2 Iron"
else
    echo "[WARN] No standard ROS 2 setup found in /opt/ros/. Ensure ROS 2 is sourced."
fi

# Build workspace packages with symlink install
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "========================================================="
echo " Build Completed Successfully! "
echo " Source workspace with: source install/setup.bash"
echo "========================================================="
