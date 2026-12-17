$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    docker compose --profile tools down
    # Stop the UDP relay that up.ps1 started.
    Get-CimInstance Win32_Process -Filter "Name='python.exe'" |
        Where-Object { $_.CommandLine -match 'udp_relay\.py' } |
        ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }
} finally { Pop-Location }
