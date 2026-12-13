#!/bin/bash
# SPDX-License-Identifier: MIT
set -euo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FW_DIR="/lib/firmware/xilinx/ocean-drive-filters"

if [ "${EUID:-$(id -u)}" -ne 0 ]; then
    exec sudo "$0" "$@"
fi

if ! command -v xmutil >/dev/null 2>&1; then
    echo "ERROR: xmutil not found on system." >&2
    exit 1
fi

for req in ocean-drive-filters.bit.bin ocean-drive-filters.dtbo shell.json; do
    if [ ! -f "$PKG_DIR/$req" ]; then
        echo "ERROR: Missing package file '$PKG_DIR/$req'." >&2
        echo "Note: Generate ocean-drive-filters.bit.bin with Vivado + Bootgen first." >&2
        exit 1
    fi
done

echo "[1/4] Installing firmware files to $FW_DIR ..."
mkdir -p "$FW_DIR"
install -m 0644 -o root -g root "$PKG_DIR/ocean-drive-filters.bit.bin" "$FW_DIR/"
install -m 0644 -o root -g root "$PKG_DIR/ocean-drive-filters.dtbo"    "$FW_DIR/"
install -m 0644 -o root -g root "$PKG_DIR/shell.json"                  "$FW_DIR/"

echo "[2/4] Ensuring uio_pdrv_genirq kernel module is loaded ..."
modprobe uio_pdrv_genirq of_id=generic-uio 2>/dev/null || modprobe uio_pdrv_genirq || true

if [ -f "$PKG_DIR/driver/od_cma.ko" ]; then
    echo "[2b/4] Loading od_cma coherent CMA buffer module ..."
    rmmod od_cma 2>/dev/null || true
    insmod "$PKG_DIR/driver/od_cma.ko"
    chmod 0666 /dev/od_cma 2>/dev/null || true
fi

echo "[3/4] Unloading previous FPGA app (if active) and loading ocean-drive-filters ..."
xmutil unloadapp 2>/dev/null || true
xmutil loadapp ocean-drive-filters

echo "[4/4] Verification:"
xmutil listapps || true
echo "FPGA state: $(cat /sys/class/fpga_manager/fpga0/state 2>/dev/null || echo unknown)"
ls -la /dev/od_cma 2>&1 || true
ls -la /sys/bus/platform/drivers/xilinx_fclk/ /sys/bus/platform/drivers/afi-fpga/ 2>&1 || true
for u in /sys/class/uio/uio*/name; do
    [ -e "$u" ] && echo "  $u -> $(cat "$u")"
done
dmesg | tail -n 25 | grep -iE "fpga|uio|ocean_drive|od_cma|fclk|afi|overlay" || true
