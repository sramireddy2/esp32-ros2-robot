<#
.SYNOPSIS
  Start the PC side: micro-ROS agent (UDP 8888) + robot_state_publisher + RViz.
.PARAMETER NoViz
  Agent only (no RViz window).
#>
param([switch]$NoViz)
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    if ($NoViz) { docker compose up -d agent } else { docker compose up -d agent viz }

    # Docker Desktop sometimes reports the port as published while no host
    # process listens on it (seen after replacing a container that used the
    # same port). The robot's UDP packets then vanish. Check and repair.
    for ($try = 1; $try -le 3; $try++) {
        Start-Sleep -Seconds 2
        if (Get-NetUDPEndpoint -LocalPort 8888 -ErrorAction SilentlyContinue) { break }
        Write-Warning "UDP 8888 is not open on this PC (Docker port forwarding); recreating the agent ($try/3)"
        docker compose up -d --force-recreate agent
    }
    if (-not (Get-NetUDPEndpoint -LocalPort 8888 -ErrorAction SilentlyContinue)) {
        Write-Warning "UDP 8888 still not open: restart Docker Desktop, then run this script again."
    }
    docker compose ps
    Write-Host "`nAgent logs: docker compose logs -f agent    Stop: ./scripts/down.ps1"
} finally { Pop-Location }
