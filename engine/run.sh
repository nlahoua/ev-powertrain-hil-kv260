#!/bin/bash
# SPDX-License-Identifier: MIT
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET_USER="${SUDO_USER:-$(id -un)}"
TARGET_HOME="$(getent passwd "$TARGET_USER" | cut -d: -f6 || true)"
[ -n "$TARGET_HOME" ] || TARGET_HOME="$HOME"
export XDG_CACHE_HOME="${XDG_CACHE_HOME:-$TARGET_HOME/.cache}"
export LD_LIBRARY_PATH="$TARGET_HOME/mali-test/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

SKIP_GDM_CHECK=0
FORCE=0
HAS_MODE=0
ARGS=()

for arg in "$@"; do
    case "$arg" in
        --offscreen|--probe-drm|--help|-h)
            SKIP_GDM_CHECK=1
            ARGS+=("$arg")
            ;;
        --mode|--mode=*|--width|--width=*)
            HAS_MODE=1
            ARGS+=("$arg")
            ;;
        --force)
            FORCE=1
            ;;
        *)
            ARGS+=("$arg")
            ;;
    esac
done

if [ "$SKIP_GDM_CHECK" -eq 0 ] && [ "$HAS_MODE" -eq 0 ]; then
    ARGS+=("--mode" "1280x720")
fi

if [ "$SKIP_GDM_CHECK" -eq 0 ] && [ "$FORCE" -eq 0 ]; then
    if command -v systemctl >/dev/null 2>&1 && systemctl is-active --quiet gdm3 2>/dev/null; then
        echo "[ocean_drive] ERROR: gdm3 is active and holds DRM master (/dev/dri/card0)." >&2
        echo "[ocean_drive] Please stop the desktop first:" >&2
        echo "    sudo systemctl stop gdm3" >&2
        echo "    $0${ARGS[*]:+ ${ARGS[*]}}" >&2
        echo "[ocean_drive] Restart desktop afterwards:" >&2
        echo "    sudo systemctl start gdm3" >&2
        echo "[ocean_drive] Alternatively: --offscreen, --probe-drm, or --force" >&2
        exit 1
    fi
fi

if [ ! -x "$DIR/ocean_drive" ]; then
    echo "[ocean_drive] Binary '$DIR/ocean_drive' not found. Please run 'make' first." >&2
    exit 1
fi

exec "$DIR/ocean_drive" ${ARGS[@]+"${ARGS[@]}"}
