#!/usr/bin/env bash
# Send N zero-velocity /cmd_vel messages at a given rate (robot stays put).
# Compare with the robot's `cmd_vel msgs` counter to measure delivery.
#   bash cmd_loss.sh <count> <rate_hz>
source /opt/ros/jazzy/setup.bash
timeout 120 ros2 topic pub -w 1 -t "$1" -r "$2" /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
echo "sent $1 at $2 Hz"
