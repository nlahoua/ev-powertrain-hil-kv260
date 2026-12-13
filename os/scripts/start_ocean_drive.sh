#!/bin/bash
# SPDX-License-Identifier: MIT
set -euo pipefail

TARGET_USER="${SUDO_USER:-$(id -un)}"
TARGET_HOME="$(getent passwd "$TARGET_USER" | cut -d: -f6)"
[ -n "$TARGET_HOME" ] || TARGET_HOME="/home/ubuntu"

APP_DIR="$TARGET_HOME/ocean_drive_kv260"
MALI_LIB="$TARGET_HOME/mali-test/lib"
export XDG_CACHE_HOME="${XDG_CACHE_HOME:-$TARGET_HOME/.cache}"

if [ ! -x "$APP_DIR/ocean_drive" ]; then
    echo "[ocean_drive] Binary not found: $APP_DIR/ocean_drive" >&2
    exit 1
fi

GDM_WAS_ACTIVE=0
if systemctl is-active --quiet gdm3 2>/dev/null; then
    GDM_WAS_ACTIVE=1
fi

run_root() {
    if [ "${EUID:-$(id -u)}" -eq 0 ]; then
        "$@"
    elif [ -t 0 ]; then
        sudo "$@"
    elif sudo -n true 2>/dev/null; then
        sudo -n "$@"
    else
        echo "[ocean_drive] ERROR: '$*' requires sudo without a TTY (configure passwordless sudo or start via 'ssh -t')." >&2
        return 1
    fi
}

find_fpga_uio() {
    local u name_val
    for u in /sys/class/uio/uio*/name; do
        [ -e "$u" ] || continue
        name_val="$(cat "$u" 2>/dev/null || true)"
        case "$name_val" in
            *ocean_drive_filters*|*ocean-drive-filters*)
                echo "/dev/$(basename "$(dirname "$u")")"
                return 0
                ;;
        esac
    done
    return 0
}

cleanup() {
    if [ "$GDM_WAS_ACTIVE" -eq 1 ]; then
        echo "[ocean_drive] Restarting desktop (gdm3)..."
        run_root systemctl start gdm3 || true
    fi
}
trap cleanup EXIT

if [ "$GDM_WAS_ACTIVE" -eq 1 ]; then
    echo "[ocean_drive] Stopping desktop (gdm3) for DRM/KMS HDMI output..."
    run_root systemctl stop gdm3
fi

HAS_MODE=0
ENABLE_FPGA=1
HAS_FPGA_FLAG=0
ARGS=()
for arg in "$@"; do
    case "$arg" in
        --mode|--mode=*|--width|--width=*)
            HAS_MODE=1
            ARGS+=("$arg")
            ;;
        --no-fpga-tiles)
            ENABLE_FPGA=0
            ;;
        --fpga-tiles)
            ENABLE_FPGA=1
            HAS_FPGA_FLAG=1
            ARGS+=("$arg")
            ;;
        *)
            ARGS+=("$arg")
            ;;
    esac
done

if [ "$ENABLE_FPGA" -eq 1 ]; then
    FPGA_UIO_DEV="$(find_fpga_uio)"
    if [ -z "$FPGA_UIO_DEV" ] || [ ! -e /dev/od_cma ]; then
        if [ -x "$TARGET_HOME/ocean_drive_pkg/install_on_kv260.sh" ]; then
            echo "[ocean_drive] Loading FPGA filter overlay (ocean-drive-filters)..."
            run_root "$TARGET_HOME/ocean_drive_pkg/install_on_kv260.sh" || true
            FPGA_UIO_DEV="$(find_fpga_uio)"
        else
            echo "[ocean_drive] WARN: FPGA overlay or /dev/od_cma not ready and ~/ocean_drive_pkg/install_on_kv260.sh is missing." >&2
        fi
    fi
    if [ -n "$FPGA_UIO_DEV" ] && { [ ! -r "$FPGA_UIO_DEV" ] || [ ! -w "$FPGA_UIO_DEV" ]; }; then
        run_root chmod 0666 "$FPGA_UIO_DEV" || true
    fi
    if [ -e /dev/od_cma ] && { [ ! -r /dev/od_cma ] || [ ! -w /dev/od_cma ]; }; then
        run_root chmod 0666 /dev/od_cma || true
    fi
    if [ "$HAS_FPGA_FLAG" -eq 0 ]; then
        ARGS+=("--fpga-tiles")
    fi
fi

if [ "$HAS_MODE" -eq 0 ]; then
    ARGS+=("--mode" "1280x720")
fi

export LD_LIBRARY_PATH="$MALI_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
"$APP_DIR/ocean_drive" ${ARGS[@]+"${ARGS[@]}"}
