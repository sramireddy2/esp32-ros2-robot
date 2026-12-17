<#
.SYNOPSIS
  Drive the robot from the keyboard (teleop_twist_keyboard -> /cmd_vel).
  i = forward, , = back, j/l = turn, k = stop, q/z = faster/slower.
#>
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try { docker compose run --rm teleop } finally { Pop-Location }
