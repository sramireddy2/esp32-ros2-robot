<#
.SYNOPSIS
  Build the firmware in the ESP-IDF container and copy flashable binaries to dist/.

.DESCRIPTION
  The source is synced into a Docker volume and built there: Windows bind
  mounts are too slow for the micro-ROS library build (thousands of files).
  `sdkconfig.defaults` is the source of truth; when it changes, the generated
  sdkconfig is discarded and regenerated.

.EXAMPLE
  ./scripts/build.ps1            # sim backend (default)
  ./scripts/build.ps1 -Clean     # wipe the build volume first
#>
param(
    [switch]$Clean,
    [string]$Image = "diffbot-idf:5.5.7"
)
# Native tools write progress to stderr; failures are detected via $LASTEXITCODE.
$ErrorActionPreference = "Continue"
$root = Split-Path -Parent $PSScriptRoot
$volume = "diffbot-fw-build"

if (-not (docker images -q $Image)) {
    Write-Host "Building toolchain image $Image ..."
    docker build -f "$root/docker/idf.Dockerfile" -t $Image "$root/docker"
    if ($LASTEXITCODE) { throw "toolchain image build failed" }
}
if ($Clean) { docker volume rm -f $volume | Out-Null }

New-Item -ItemType Directory -Force "$root/dist" | Out-Null

# Container-side steps live in fw_build.sh (also runnable on Linux/CI).

docker run --rm `
    -v "${root}:/src:ro" `
    -v "${volume}:/work" `
    -v "${root}/dist:/dist" `
    $Image bash /src/scripts/fw_build.sh
if ($LASTEXITCODE) { throw "firmware build failed" }
Write-Host "`nBinaries in dist/bin. Flash with ./scripts/flash.ps1"
