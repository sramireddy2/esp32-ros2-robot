<#
.SYNOPSIS
  Start the PC side: micro-ROS agent + UDP relay + robot_state_publisher + RViz.
.DESCRIPTION
  The robot sends to UDP 8888 on this PC. A native relay (tools/udp_relay.py)
  owns that port and passes the traffic to the agent container over localhost
  (127.0.0.1:8889). Docker Desktop's own forwarding of LAN UDP goes through a
  user-space proxy that adds 150-250 ms latency spikes; its localhost path is
  far steadier. The relay also recreates the agent container if Docker loses
  its port listener (seen after `docker restart`, i.e. after an agent crash).
  See the README's engineering notes.
.PARAMETER NoViz
  Agent only (no RViz window).
#>
param([switch]$NoViz)
$root = Split-Path -Parent $PSScriptRoot
$relayLog = Join-Path $env:TEMP "diffbot-udp-relay.log"
Push-Location $root
try {
    if ($NoViz) { docker compose up -d agent } else { docker compose up -d agent viz }

    # Docker Desktop sometimes reports the port as published while no host
    # process listens on it (seen after replacing a container that used the
    # same port). The robot's UDP packets then vanish. Check and repair.
    for ($try = 1; $try -le 3; $try++) {
        Start-Sleep -Seconds 2
        if (Get-NetUDPEndpoint -LocalAddress 127.0.0.1 -LocalPort 8889 -ErrorAction SilentlyContinue) { break }
        Write-Warning "agent port 127.0.0.1:8889 is not open (Docker port forwarding); recreating the agent ($try/3)"
        docker compose up -d --force-recreate agent
    }
    if (-not (Get-NetUDPEndpoint -LocalAddress 127.0.0.1 -LocalPort 8889 -ErrorAction SilentlyContinue)) {
        Write-Warning "agent port still not open: restart Docker Desktop, then run this script again."
    }

    # The relay: one per PC, left running in the background.
    $relay = Get-CimInstance Win32_Process -Filter "Name='python.exe'" | Where-Object { $_.CommandLine -match 'udp_relay\.py' }
    if (-not $relay) {
        $owner = Get-NetUDPEndpoint -LocalPort 8888 -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($owner) {
            $name = (Get-Process -Id $owner.OwningProcess -ErrorAction SilentlyContinue).ProcessName
            Write-Warning "UDP 8888 is already taken by '$name' (an older agent container publishing 8888?). Run ./scripts/down.ps1 first."
        } else {
            Start-Process python -ArgumentList "`"$root\tools\udp_relay.py`"", "--heal" -WindowStyle Hidden `
                -RedirectStandardOutput $relayLog -RedirectStandardError "$relayLog.err" | Out-Null
            Start-Sleep -Seconds 1
        }
    }
    if (Get-NetUDPEndpoint -LocalPort 8888 -ErrorAction SilentlyContinue) {
        Write-Host "UDP relay listening on 8888 -> agent 127.0.0.1:8889 (log: $relayLog)"
    } else {
        Write-Warning "UDP relay is not listening on 8888; see $relayLog.err"
    }

    docker compose ps
    Write-Host "`nAgent logs: docker compose logs -f agent    Stop: ./scripts/down.ps1"
} finally { Pop-Location }
