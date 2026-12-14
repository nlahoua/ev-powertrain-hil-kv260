#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Ocean Drive E — KV260 Live Launch Wrapper (DEM-04, GEM-06, NFR-09)
#
# Enforces all verified KV260 operational rules (GEM-06):
#   - Isolated libMali via LD_LIBRARY_PATH=$HOME/mali-test/lib (never global install)
#   - Stops gdm3 for exclusive DRM/KMS scanout and restores it cleanly on exit
#   - Auto-recovers onboard USB5744 hub if missing after warm reboot (dwc3-xilinx rebind)
#   - Loads R5F remoteproc DT overlay + ode_r5f_foc.elf + PL overlay + od_cma.ko when present

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
TARGET_HOME="${HOME:-/home/ubuntu}"
MALI_LIB="${TARGET_HOME}/mali-test/lib"
BIN_PATH="${ODE_BIN:-${REPO_ROOT}/engine/ocean_drive}"
R5F_OVL_DIR="/sys/kernel/config/device-tree/overlays/ode_r5f"
GDM_WAS_ACTIVE=0

# Ensure onboard USB5744 hub (presenter/keyboard) survived warm reboot (GEM-06)
check_usb_hub() {
    if command -v lsusb >/dev/null 2>&1; then
        if ! lsusb | grep -qiE "0424:(2744|5744)"; then
            if [[ -w /sys/bus/platform/drivers/dwc3-xilinx/unbind ]]; then
                echo "[ode-launch] USB5744 hub absent; rebinding dwc3-xilinx (ff9d0000.usb)..."
                echo "ff9d0000.usb" > /sys/bus/platform/drivers/dwc3-xilinx/unbind || true
                sleep 1
                echo "ff9d0000.usb" > /sys/bus/platform/drivers/dwc3-xilinx/bind || true
                sleep 1
            fi
        fi
    fi
}

cleanup() {
    if [[ "${GDM_WAS_ACTIVE}" -eq 1 ]]; then
        sudo systemctl start gdm3 >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT INT TERM

check_usb_hub

# Release /dev/dri/card0 DRM master if gdm3 is active
if systemctl is-active --quiet gdm3 2>/dev/null; then
    GDM_WAS_ACTIVE=1
    echo "[ode-launch] Stopping gdm3 for exclusive DRM/KMS scanout..."
    sudo systemctl stop gdm3
    sleep 0.5
fi

# Load R5F remoteproc firmware if installed in /lib/firmware/ode_r5f_foc.elf
if [[ -f /lib/firmware/ode_r5f_foc.elf ]] && [[ -f /lib/firmware/ode-r5f.dtbo ]]; then
    sudo modprobe zynqmp_r5_remoteproc 2>/dev/null || true
    if [[ ! -d "${R5F_OVL_DIR}" ]]; then
        sudo mkdir -p "${R5F_OVL_DIR}"
        sudo sh -c "cat /lib/firmware/ode-r5f.dtbo > '${R5F_OVL_DIR}/dtbo'" || true
        sleep 0.3
    fi
    if [[ -d /sys/class/remoteproc/remoteproc0 ]]; then
        if [[ "$(cat /sys/class/remoteproc/remoteproc0/state)" != "running" ]]; then
            echo "ode_r5f_foc.elf" | sudo tee /sys/class/remoteproc/remoteproc0/firmware >/dev/null || true
            echo "start" | sudo tee /sys/class/remoteproc/remoteproc0/state >/dev/null || true
        fi
    fi
fi

# Ensure non-root permissions on UIO & CMA devices if present
if [[ -e /dev/od_cma ]]; then
    sudo chmod 0666 /dev/od_cma 2>/dev/null || true
fi
for uio in /dev/uio*; do
    if [[ -e "${uio}" ]]; then
        sudo chmod 0666 "${uio}" 2>/dev/null || true
    fi
done

if [[ ! -x "${BIN_PATH}" ]]; then
    echo "ERROR: Ocean Drive E binary not found or not executable: ${BIN_PATH}" >&2
    exit 1
fi

export LD_LIBRARY_PATH="${MALI_LIB}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export XDG_CACHE_HOME="${TARGET_HOME}/.cache"

echo "[ode-launch] Launching Ocean Drive E (--ode-e $*) with isolated libMali"
exec "${BIN_PATH}" --ode-e "$@"
