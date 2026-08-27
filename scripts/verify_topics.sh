#!/usr/bin/env bash
# Topic verification script for testing live data flow

set -e

echo "========================================================="
echo " Verifying ROS 2 Topic Rates and Active Nodes "
echo "========================================================="

echo -e "\n[1] Checking Active Nodes:"
ros2 node list

echo -e "\n[2] Checking Active Topics:"
ros2 topic list

echo -e "\n[3] Running System Diagnostics:"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" &> /dev/null && pwd)"
python3 "$SCRIPT_DIR/test_system_health.py"
