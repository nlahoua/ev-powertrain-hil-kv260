#!/bin/bash
# SPDX-License-Identifier: MIT
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET_USER="${SUDO_USER:-$(id -un)}"
TARGET_HOME="$(getent passwd "$TARGET_USER" | cut -d: -f6 || true)"
[ -n "$TARGET_HOME" ] || TARGET_HOME="$HOME"

USE_FPGA=1
PRES_FLAG="--presentation"
HUD_FLAG="--hud"
CAPTURE_MODE=0
CAPTURE_DIR="$TARGET_HOME/portfolio_shots"
EXTRA_ARGS=()

while [ "$#" -gt 0 ]; do
    arg="$1"
    case "$arg" in
        --once)
            PRES_FLAG="--presentation-once"
            ;;
        --no-fpga|--no-fpga-tiles)
            USE_FPGA=0
            ;;
        --no-hud)
            HUD_FLAG="--no-hud"
            ;;
        --hud)
            HUD_FLAG="--hud"
            ;;
        --capture-portfolio)
            CAPTURE_MODE=1
            if [ "${2:-}" != "" ] && [[ "${2:-}" != -* ]]; then
                CAPTURE_DIR="$2"
                shift
            fi
            ;;
        --help|-h)
            cat <<'EOF'
Usage: present_ocean_drive.sh [options]
Guided active-driving presentation (96s, 8 chapters, live telemetry HUD + FPGA PiP).

Options:
  --once                     Run all 8 chapters once (96s) and exit cleanly
  --no-fpga                  Disable the 4 FPGA hardware filter PiP tiles
  --no-hud                   Start presentation without the telemetry HUD overlay
  --capture-portfolio [dir]  Render 4 offscreen portfolio screenshots (default: ~/portfolio_shots)
  --mode WxH                 Override display resolution (default: 1280x720)
  -h, --help                 Show this help
EOF
            exit 0
            ;;
        *)
            EXTRA_ARGS+=("$arg")
            ;;
    esac
    shift
done

if [ "$CAPTURE_MODE" -eq 1 ]; then
    BIN="$DIR/ocean_drive"
    [ -x "$BIN" ] || BIN="$TARGET_HOME/ocean_drive_kv260/ocean_drive"
    [ -x "$BIN" ] || BIN="$DIR/../../engine/ocean_drive"
    if [ ! -x "$BIN" ]; then
        echo "[present_demo] Error: ocean_drive binary not found." >&2
        exit 1
    fi
    if pgrep -x ocean_drive >/dev/null 2>&1; then
        echo "[present_demo] WARNING: another 'ocean_drive' instance is running (may share Mali-400 GPU / /dev/uio)." >&2
        echo "[present_demo] Stop the live HDMI demo first for uncontended FPS & FPGA PiP tiles." >&2
    fi
    mkdir -p "$CAPTURE_DIR"
    export LD_LIBRARY_PATH="$TARGET_HOME/mali-test/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export XDG_CACHE_HOME="${XDG_CACHE_HOME:-$TARGET_HOME/.cache}"

    SHOTS=("4:01_golden_hour_hud" "40:02_rainy_neon_hud" "54:03_hero_orbit_hud" "78:04_aerial_skyline_hud")
    for entry in "${SHOTS[@]}"; do
        t="${entry%%:*}"
        name="${entry#*:}"
        ppm="$CAPTURE_DIR/${name}.ppm"
        FPGA_ARG=()
        [ "$USE_FPGA" -eq 1 ] && FPGA_ARG=("--fpga-tiles")
        echo "[present_demo] Capturing $ppm (t=${t}s)..."
        "$BIN" --offscreen --presentation "$HUD_FLAG" ${FPGA_ARG[@]+"${FPGA_ARG[@]}"} \
            --presentation-seek "$t" --frames 15 --screenshot "$ppm"
    done

    if command -v python3 >/dev/null 2>&1; then
        python3 - "$CAPTURE_DIR" <<'PY' || true
import glob, os, sys
try:
    from PIL import Image
except ImportError:
    print("[present_demo] Pillow not installed; keeping raw .ppm files.")
    sys.exit(0)
d = sys.argv[1]
for p in sorted(glob.glob(os.path.join(d, "*.ppm"))):
    out = os.path.splitext(p)[0] + ".png"
    Image.open(p).save(out)
    print("[present_demo] Converted", out)
PY
    fi
    exit 0
fi

START_WRAPPER=""
if [ -x "$TARGET_HOME/start_ocean_drive.sh" ]; then
    START_WRAPPER="$TARGET_HOME/start_ocean_drive.sh"
elif [ -x "$DIR/start_ocean_drive.sh" ]; then
    START_WRAPPER="$DIR/start_ocean_drive.sh"
fi

if [ -n "$START_WRAPPER" ]; then
    ARGS=("$PRES_FLAG" "$HUD_FLAG")
    if [ "$USE_FPGA" -eq 1 ]; then
        ARGS+=("--fpga-tiles")
    else
        ARGS+=("--no-fpga-tiles")
    fi
    ARGS+=(${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"})
    exec "$START_WRAPPER" "${ARGS[@]}"
fi

if [ -x "$DIR/run.sh" ]; then
    ARGS=("$PRES_FLAG" "$HUD_FLAG")
    if [ "$USE_FPGA" -eq 1 ]; then
        ARGS+=("--fpga-tiles")
    fi
    ARGS+=(${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"})
    exec "$DIR/run.sh" "${ARGS[@]}"
fi

echo "[present_demo] Error: neither start_ocean_drive.sh nor run.sh found." >&2
exit 1
