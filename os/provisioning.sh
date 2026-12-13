#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Idempotent Ubuntu 24.04 Kria KV260 provisioning skeleton for Ocean Drive.
# Target OS: Canonical Ubuntu 24.04 LTS for AMD Kria (kernel 6.8.0-1036-xilinx).
#
# Usage:
#   sudo ./os/provisioning.sh [--user ubuntu] [--mali-dir /home/ubuntu/mali-test]
#
# Notes:
#   - Does NOT install libegl-mali-xlnx system-wide (breaks GNOME/mutter 46).
#   - Leaves system sudo configuration untouched and embeds no credentials.
#   - See os/flash.md for flashing, ICS networking, and SSH key setup.

set -euo pipefail

TARGET_KERNEL="6.8.0-1036-xilinx"
TARGET_USER="${SUDO_USER:-ubuntu}"
TARGET_HOME=""
MALI_DIR=""

while [ "$#" -gt 0 ]; do
    case "$1" in
        --user)
            TARGET_USER="${2:?missing value for --user}"
            shift 2
            ;;
        --mali-dir)
            MALI_DIR="${2:?missing value for --mali-dir}"
            shift 2
            ;;
        -h|--help)
            echo "Usage: sudo $0 [--user <username>] [--mali-dir <path>]"
            exit 0
            ;;
        *)
            echo "ERROR: Unknown argument: $1" >&2
            exit 2
            ;;
    esac
done

if [ "${EUID:-$(id -u)}" -ne 0 ]; then
    echo "ERROR: Run this script with sudo/root privileges." >&2
    exit 1
fi

if ! id "$TARGET_USER" >/dev/null 2>&1; then
    echo "ERROR: Target user '$TARGET_USER' does not exist." >&2
    exit 1
fi

TARGET_HOME="$(getent passwd "$TARGET_USER" | cut -d: -f6)"
if [ -z "$MALI_DIR" ]; then
    MALI_DIR="$TARGET_HOME/mali-test"
fi

echo "=== Ocean Drive KV260 Provisioning ==="
echo "User     : $TARGET_USER ($TARGET_HOME)"
echo "Mali dir : $MALI_DIR"
echo "Kernel   : $(uname -r) (target: $TARGET_KERNEL)"

if [ "$(uname -r)" != "$TARGET_KERNEL" ]; then
    echo "WARN: Running kernel '$(uname -r)' differs from target '$TARGET_KERNEL'."
    echo "      Ensure linux-headers-$(uname -r) is installed before compiling od_cma.ko."
fi

# ---------------------------------------------------------------------------
# 1. Wait for unattended-upgrades / dpkg lock & install base build packages
# ---------------------------------------------------------------------------
echo "[1/5] Installing build, DRM/GBM, and diagnostic packages..."
export DEBIAN_FRONTEND=noninteractive

# Upgrade snapd/apparmor first on fresh Kria 24.04 images to avoid Snap hook errors.
apt-get -o DPkg::Lock::Timeout=1800 -f install -y
apt-get -o DPkg::Lock::Timeout=1800 update
apt-get -o DPkg::Lock::Timeout=1800 install -y --only-upgrade snapd apparmor || true

apt-get -o DPkg::Lock::Timeout=1800 install -y \
    build-essential \
    pkg-config \
    libdrm-dev \
    libgbm-dev \
    device-tree-compiler \
    wayland-utils \
    strace \
    "linux-headers-$(uname -r)"

# TODO: Optional benchmark tools for GPU validation:
#   apt-get install -y glmark2-es2-x11 glmark2-es2-wayland glmark2-es2-drm

# ---------------------------------------------------------------------------
# 2. Group memberships for DRM/KMS (/dev/dri/card0) and Mali (/dev/mali)
# ---------------------------------------------------------------------------
echo "[2/5] Ensuring '$TARGET_USER' is a member of 'video' and 'render'..."
usermod -aG video,render "$TARGET_USER"

# ---------------------------------------------------------------------------
# 3. Isolated Mali-400 user-space library extraction (never apt-install globally)
# ---------------------------------------------------------------------------
echo "[3/5] Setting up isolated Mali-400 libraries in $MALI_DIR/lib..."
if [ -L "$MALI_DIR/lib/libEGL.so.1" ] && [ -e "$MALI_DIR/lib/libMali.so.9" ]; then
    echo "      Isolated Mali symlinks already present; skipping download."
else
    TMP_MALI_DIR="$(mktemp -d /tmp/malipkg.XXXXXX)"
    trap 'rm -rf "$TMP_MALI_DIR"' EXIT

    (
        cd "$TMP_MALI_DIR"
        apt-get -o DPkg::Lock::Timeout=1800 download libegl-mali-xlnx
    )

    mkdir -p "$MALI_DIR/lib"
    dpkg-deb -x "$TMP_MALI_DIR"/libegl-mali-xlnx_*.deb "$MALI_DIR"

    MALI_IMPL="$MALI_DIR/usr/lib/aarch64-linux-gnu/mali/wayland/libMali.so.9.0"
    if [ ! -f "$MALI_IMPL" ]; then
        echo "ERROR: Expected Mali library not found at $MALI_IMPL" >&2
        exit 1
    fi

    for lib in libEGL.so.1 libGLESv1_CM.so.1 libGLESv2.so.2 libgbm.so.1 libMali.so.9; do
        ln -sfn "$MALI_IMPL" "$MALI_DIR/lib/$lib"
    done

    chown -R "$TARGET_USER:$TARGET_USER" "$MALI_DIR"
fi

# ---------------------------------------------------------------------------
# 4. Network, USB-Hub, and FPGA runtime checks (placeholders for site config)
# ---------------------------------------------------------------------------
echo "[4/5] Checking Kria FPGA/UIO runtime..."
modprobe uio_pdrv_genirq of_id=generic-uio 2>/dev/null || modprobe uio_pdrv_genirq || true

if command -v xmutil >/dev/null 2>&1; then
    xmutil listapps || true
else
    echo "WARN: xmutil not found. Install Kria xlnx-firmware/xmutil tooling if missing."
fi

# TODO: Configure static/ICS Ethernet profile via nmcli if required by your bench:
#   See os/flash.md Section 2 for the RFC 5737 example profile (e.g., 192.0.2.2/24;
#   substitute your actual Windows ICS or lab LAN subnet).

# TODO: Build and install out-of-tree od_cma.ko against $(uname -r):
#   make -C hardware/driver KDIR="/lib/modules/$(uname -r)/build"

# ---------------------------------------------------------------------------
# 5. Systemd services (os/systemd/)
# ---------------------------------------------------------------------------
echo "[5/5] Systemd unit hookup..."
# TODO: Install and enable systemd units from os/systemd/ (e.g., ocean-drive-logger.service).

echo "Provisioning complete. Re-login or reboot (cold power-cycle) if group memberships changed."
