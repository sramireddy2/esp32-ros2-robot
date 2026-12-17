<#
.SYNOPSIS
  Build and run the host unit + closed-loop tests (with ASan/UBSan) in the toolchain container.
#>
param([string]$Image = "diffbot-idf:5.5.7")
$root = Split-Path -Parent $PSScriptRoot
docker run --rm -v "${root}:/src:ro" $Image bash -c `
    "cmake -S /src/tests/host -B /tmp/b -DCMAKE_BUILD_TYPE=Debug >/dev/null && cmake --build /tmp/b -j && /tmp/b/host_tests"
exit $LASTEXITCODE
