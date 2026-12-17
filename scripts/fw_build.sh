#!/usr/bin/env bash
# Runs INSIDE the toolchain container (see build.ps1):
#   /src  = repository (read-only bind mount)
#   /work = Docker volume (fast builds, micro-ROS cache survives between runs)
#   /dist = output folder on the host
set -euo pipefail

mkdir -p /work/fw
rsync -a --delete \
  --exclude build --exclude managed_components --exclude sdkconfig --exclude sdkconfig.old \
  --exclude .defaults.stamp --exclude dependencies.lock \
  /src/firmware/ /work/fw/
cd /work/fw

# sdkconfig.defaults is the source of truth: regenerate sdkconfig when it changes.
if ! cmp -s sdkconfig.defaults .defaults.stamp; then
  echo ">> sdkconfig.defaults changed: regenerating sdkconfig"
  rm -f sdkconfig
  cp sdkconfig.defaults .defaults.stamp
fi

idf.py build
idf.py size | tee /dist/size.txt

rm -rf /dist/bin
mkdir -p /dist/bin/bootloader /dist/bin/partition_table
cp build/flash_args build/flasher_args.json build/*.bin build/*.elf build/*.map /dist/bin/
cp build/bootloader/bootloader.bin /dist/bin/bootloader/
cp build/partition_table/partition-table.bin /dist/bin/partition_table/
cp dependencies.lock /dist/dependencies.lock
