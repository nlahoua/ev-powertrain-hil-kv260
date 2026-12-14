#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Install & load Ocean Drive E PL Overlay + Cortex-R5F_0 FOC Firmware on KV260
set -euo pipefail

PKG_DIR="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"
APP_NAME="ocean-drive-e"
FW_DIR="/lib/firmware/xilinx/${APP_NAME}"

echo "=== [1/5] Compile ocean-drive-e.dtbo ==="
dtc -@ -I dts -O dtb -o "${PKG_DIR}/${APP_NAME}.dtbo" "${PKG_DIR}/${APP_NAME}.dtsi"

echo "=== [2/5] Install PL firmware to ${FW_DIR} ==="
sudo mkdir -p "${FW_DIR}"
sudo install -m 0644 -o root -g root "${PKG_DIR}/${APP_NAME}.bit.bin" "${FW_DIR}/${APP_NAME}.bit.bin"
sudo install -m 0644 -o root -g root "${PKG_DIR}/${APP_NAME}.dtbo"    "${FW_DIR}/${APP_NAME}.dtbo"
sudo install -m 0644 -o root -g root "${PKG_DIR}/shell.json"          "${FW_DIR}/shell.json"

if [[ -f "${PKG_DIR}/ode_r5f_foc.elf" ]]; then
    sudo install -m 0644 -o root -g root "${PKG_DIR}/ode_r5f_foc.elf" /lib/firmware/ode_r5f_foc.elf
fi
if [[ -f "${PKG_DIR}/ode-r5f.dtsi" ]]; then
    dtc -@ -I dts -O dtb -o "${PKG_DIR}/ode-r5f.dtbo" "${PKG_DIR}/ode-r5f.dtsi"
    sudo install -m 0644 -o root -g root "${PKG_DIR}/ode-r5f.dtbo" /lib/firmware/ode-r5f.dtbo
fi

echo "=== [3/5] Load uio_pdrv_genirq & od_cma.ko ==="
sudo modprobe uio_pdrv_genirq of_id=generic-uio
if [[ ! -e /dev/od_cma ]] && [[ -f "${PKG_DIR}/od_cma.ko" ]]; then
    sudo insmod "${PKG_DIR}/od_cma.ko" || true
fi
[[ -e /dev/od_cma ]] && sudo chmod 0666 /dev/od_cma || true

echo "=== [4/5] Load ${APP_NAME} via xmutil ==="
sudo xmutil unloadapp >/dev/null 2>&1 || true
sudo xmutil loadapp "${APP_NAME}"
sleep 0.3
for u in /dev/uio*; do
    [[ -e "${u}" ]] && sudo chmod 0666 "${u}" || true
done

echo "=== [5/5] Verify UIO devices & FPGA state ==="
cat /sys/class/fpga_manager/fpga0/state
for u in /sys/class/uio/uio*; do
    [[ -f "${u}/name" ]] && echo "  $(basename "${u}"): $(cat "${u}/name")"
done
sudo xmutil listapps
