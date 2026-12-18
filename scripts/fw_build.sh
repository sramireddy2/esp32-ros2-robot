#!/usr/bin/env bash
# Runs INSIDE the toolchain container (see build.ps1):
#   /src  = repository (read-only bind mount)
#   /work = Docker volume (fast builds, micro-ROS cache survives between runs)
#   /dist = output folder on the host
set -euo pipefail

mkdir -p /work/fw
rsync -a --delete \
  --exclude build --exclude managed_components --exclude sdkconfig --exclude sdkconfig.old \
  --exclude .defaults.stamp --exclude .microros.stamp --exclude dependencies.lock \
  /src/firmware/ /work/fw/
cd /work/fw

# sdkconfig.defaults is the source of truth: regenerate sdkconfig when it changes.
if ! cmp -s sdkconfig.defaults .defaults.stamp; then
  echo ">> sdkconfig.defaults changed: regenerating sdkconfig"
  rm -f sdkconfig
  cp sdkconfig.defaults .defaults.stamp
fi

# The micro-ROS component only builds libmicroros.a when it is missing: edits to
# app-colcon.meta (stream sizes, entity limits) or extra_ros_packages would be
# silently ignored. Clean the library when those inputs change.
MICROROS_DIR=managed_components/micro-ros__micro_ros_espidf_component
microros_inputs() { cat app-colcon.meta; find extra_ros_packages -type f | sort | xargs cat; }
if [ -d "$MICROROS_DIR" ] && ! microros_inputs | cmp -s - .microros.stamp; then
  echo ">> micro-ROS configuration changed: rebuilding libmicroros (takes several minutes)"
  make -C "$MICROROS_DIR" -f libmicroros.mk clean
fi

idf.py build
microros_inputs > .microros.stamp
idf.py size | tee /dist/size.txt

rm -rf /dist/bin
mkdir -p /dist/bin/bootloader /dist/bin/partition_table
cp build/flash_args build/flasher_args.json build/*.bin build/*.elf build/*.map /dist/bin/
cp build/bootloader/bootloader.bin /dist/bin/bootloader/
cp build/partition_table/partition-table.bin /dist/bin/partition_table/
cp dependencies.lock /dist/dependencies.lock
