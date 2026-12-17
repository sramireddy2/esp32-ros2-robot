$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try { docker compose --profile tools down } finally { Pop-Location }
