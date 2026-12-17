<#
.SYNOPSIS
  Run any `ros2` CLI command on the robot's ROS graph.
.EXAMPLE
  ./scripts/ros.ps1 topic list
  ./scripts/ros.ps1 topic hz /odom
  ./scripts/ros.ps1 topic echo /diagnostics --once
  ./scripts/ros.ps1 topic pub --once /estop std_msgs/msg/Bool "{data: true}"
#>
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try { docker compose run --rm cli ros2 @args } finally { Pop-Location }
