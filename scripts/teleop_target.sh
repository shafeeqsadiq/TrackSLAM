#!/usr/bin/env bash
# Teleoperation script to drive the target ball manually with keyboard

echo "========================================================="
echo " Target Ball Keyboard Teleoperation "
echo " Driving target model on topic: /target/cmd_vel "
echo "========================================================="

ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/target/cmd_vel
