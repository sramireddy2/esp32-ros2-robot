<#
.SYNOPSIS
  Flash dist/bin (from build.ps1) to the ESP32 with esptool on Windows.
.EXAMPLE
  ./scripts/flash.ps1 -Port COM5
#>
param(
    [string]$Port = "COM5",
    [int]$Baud = 921600
)
# Native tools write progress to stderr; failures are detected via $LASTEXITCODE.
$ErrorActionPreference = "Continue"
$bin = Join-Path (Split-Path -Parent $PSScriptRoot) "dist/bin"
if (-not (Test-Path "$bin/flash_args")) { throw "no build found: run ./scripts/build.ps1 first" }

# flash_args: first line = flash options, then "<offset> <file>" pairs.
# esptool v5 spells options with dashes (--flash-mode), IDF writes underscores.
$lines = Get-Content "$bin/flash_args" | Where-Object { $_.Trim() }
$opts = ($lines[0] -replace '--flash_(\w+)', '--flash-$1') -split '\s+' | Where-Object { $_ }
$pairs = $lines | Select-Object -Skip 1 | ForEach-Object { $_ -split '\s+' } | Where-Object { $_ }

Push-Location $bin
try {
    python -m esptool --chip esp32 --port $Port --baud $Baud --before default-reset --after hard-reset `
        write-flash @opts @pairs
    if ($LASTEXITCODE) { throw "flashing failed" }
} finally { Pop-Location }
