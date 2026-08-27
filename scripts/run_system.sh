#!/usr/bin/env bash
# Master run script for Dynamic Target Tracker & Follower Robot Stack

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" &> /dev/null && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"

cd "$WS_DIR"

if [ -f "install/setup.bash" ]; then
    source install/setup.bash
else
    echo "[ERROR] install/setup.bash not found. Please run ./scripts/build.sh first."
    exit 1
fi

echo "========================================================="
echo " Launching Dynamic Target Tracker & Follower Full System "
echo "========================================================="

# Launch master bringup with all nodes
ros2 launch target_follower_bringup follower_bringup.launch.py "$@"
