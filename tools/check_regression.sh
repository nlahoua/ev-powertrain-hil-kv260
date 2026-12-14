#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Regression check for Ocean Drive KV260 (Mesa offscreen + HLS CSIM PPM).
# Usage: tools/check_regression.sh
# Environment overrides:
#   APP_DIR         Path to app directory (auto-detected if unset)
#   OVERLAY_DIR     Path to FPGA overlay directory (auto-detected if unset)
#   BASELINE_DIR    Path to golden master baseline (auto-detected if unset)
#   OUT_DIR         Temp output dir for rendered frames (<app>/preview/_reg_check)
#   CSIM_PPM        Path to HLS CSIM P6 PPM (<overlay>/hls/csim_atlas_640x360.ppm)
#   DOCKER_IMAGE    Docker preview image (default: kv260-preview)
#   MAX_MEAN_DIFF   Allowed mean per-channel pixel diff 0..255 (default: 0.05)
#   MAX_PIXEL_DIFF  Allowed max per-channel pixel diff 0..255 (default: 2)
#   KEEP_REG_OUT    Set to 1 to keep rendered _reg_check frames after pass

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DOCKER_IMAGE="${DOCKER_IMAGE:-kv260-preview}"
MAX_MEAN_DIFF="${MAX_MEAN_DIFF:-0.05}"
MAX_PIXEL_DIFF="${MAX_PIXEL_DIFF:-2}"
KEEP_REG_OUT="${KEEP_REG_OUT:-0}"

detect_app_dir() {
    local candidate
    for candidate in \
        "$ROOT_DIR/engine" \
        "$ROOT_DIR/ocean_drive_kv260" \
        "$ROOT_DIR/app" \
        "$ROOT_DIR/src"
    do
        if [[ -f "$candidate/Makefile" ]]; then
            printf '%s\n' "$candidate"
            return 0
        fi
    done
    return 1
}

detect_overlay_dir() {
    local candidate
    for candidate in \
        "$ROOT_DIR/hardware" \
        "$ROOT_DIR/overlay" \
        "$ROOT_DIR/fpga" \
        "$ROOT_DIR/hw"
    do
        if [[ -d "$candidate/hls" && ( -f "$candidate/hls/run_hls.tcl" || -f "$candidate/hls/csim_atlas_640x360.ppm" ) ]]; then
            printf '%s\n' "$candidate"
            return 0
        fi
    done
    return 1
}

detect_baseline_dir() {
    local app_dir="$1"
    local candidate
    for candidate in \
        "$ROOT_DIR/tests/golden" \
        "$app_dir/preview/baseline" \
        "$ROOT_DIR/engine/preview/baseline" \
        "$ROOT_DIR/ocean_drive_kv260/preview/baseline" \
        "$ROOT_DIR/preview/baseline"
    do
        if [[ -d "$candidate/mood0" ]]; then
            printf '%s\n' "$candidate"
            return 0
        fi
    done
    return 1
}

to_rel_path() {
    local target="$1"
    local root_real target_real
    root_real="$(cd "$ROOT_DIR" && pwd -P)"
    if [[ -d "$target" ]]; then
        target_real="$(cd "$target" && pwd -P)"
    else
        local parent base
        parent="$(dirname "$target")"
        base="$(basename "$target")"
        mkdir -p "$parent"
        target_real="$(cd "$parent" && pwd -P)/$base"
    fi
    case "$target_real" in
        "$root_real"/*)
            printf '%s\n' "${target_real#"$root_real"/}"
            ;;
        "$root_real")
            printf '.\n'
            ;;
        *)
            echo "ERROR: Path '$target_real' must reside inside repo root '$root_real'" >&2
            return 1
            ;;
    esac
}

if [[ -z "${APP_DIR:-}" ]]; then
    APP_DIR="$(detect_app_dir)" || {
        echo "ERROR: Could not auto-detect APP_DIR with Makefile under $ROOT_DIR" >&2
        exit 1
    }
fi

if [[ -z "${OVERLAY_DIR:-}" ]]; then
    OVERLAY_DIR="$(detect_overlay_dir)" || {
        echo "ERROR: Could not auto-detect OVERLAY_DIR under $ROOT_DIR" >&2
        exit 1
    }
fi

if [[ -z "${BASELINE_DIR:-}" ]]; then
    BASELINE_DIR="$(detect_baseline_dir "$APP_DIR")" || {
        echo "ERROR: Could not auto-detect golden master baseline (mood0..2)" >&2
        exit 1
    }
fi

OUT_DIR="${OUT_DIR:-$APP_DIR/preview/_reg_check}"
CSIM_PPM="${CSIM_PPM:-$OVERLAY_DIR/hls/csim_atlas_640x360.ppm}"

APP_REL="$(to_rel_path "$APP_DIR")"
OVERLAY_REL="$(to_rel_path "$OVERLAY_DIR")"
BASELINE_REL="$(to_rel_path "$BASELINE_DIR")"
OUT_REL="$(to_rel_path "$OUT_DIR")"
CSIM_PPM_REL="$(to_rel_path "$CSIM_PPM")"

if command -v cygpath >/dev/null 2>&1; then
    HOST_ROOT="$(cygpath -m "$ROOT_DIR")"
else
    HOST_ROOT="$ROOT_DIR"
fi

echo "[reg] ROOT_DIR=$ROOT_DIR"
echo "[reg] APP_REL=$APP_REL"
echo "[reg] BASELINE_REL=$BASELINE_REL"
echo "[reg] OUT_REL=$OUT_REL"
echo "[reg] CSIM_PPM_REL=$CSIM_PPM_REL"
echo "[reg] Tolerance: mean <= $MAX_MEAN_DIFF, max <= $MAX_PIXEL_DIFF (Docker image: $DOCKER_IMAGE)"

MSYS_NO_PATHCONV=1 docker run --rm -i \
    -v "$HOST_ROOT:/repo" \
    -e APP_REL="$APP_REL" \
    -e OVERLAY_REL="$OVERLAY_REL" \
    -e BASELINE_REL="$BASELINE_REL" \
    -e OUT_REL="$OUT_REL" \
    -e CSIM_PPM_REL="$CSIM_PPM_REL" \
    -e MAX_MEAN_DIFF="$MAX_MEAN_DIFF" \
    -e MAX_PIXEL_DIFF="$MAX_PIXEL_DIFF" \
    -e KEEP_REG_OUT="$KEEP_REG_OUT" \
    "$DOCKER_IMAGE" bash -s <<'CONTAINER_EOF'
set -euo pipefail

APP_PATH="/repo/$APP_REL"
BASE_PATH="/repo/$BASELINE_REL"
OUT_PATH="/repo/$OUT_REL"
CSIM_PATH="/repo/$CSIM_PPM_REL"

cleanup() {
    if [[ "${KEEP_REG_OUT:-0}" != "1" ]]; then
        rm -rf "$OUT_PATH"
    fi
}
trap cleanup EXIT

echo "[reg] 1/4 Building PLATFORM=mesa -j4 with -Werror..."
rm -rf /tmp/reg_build && mkdir -p /tmp/reg_build/engine /tmp/reg_build/hardware/common /tmp/reg_build/hardware/driver
tar -C "$APP_PATH" \
    --exclude='./preview' \
    --exclude='./build' \
    --exclude='./screenshots' \
    -cf - . | tar -C /tmp/reg_build/engine -xf -
cp -a "/repo/$OVERLAY_REL/common/." /tmp/reg_build/hardware/common/
cp -a "/repo/$OVERLAY_REL/driver/." /tmp/reg_build/hardware/driver/
if [[ -d "/repo/firmware" ]]; then
    mkdir -p /tmp/reg_build/firmware
    cp -a "/repo/firmware/." /tmp/reg_build/firmware/
fi

make -C /tmp/reg_build/engine clean >/dev/null 2>&1 || true
if ! make -C /tmp/reg_build/engine PLATFORM=mesa -j4 CC="gcc -Werror" > /tmp/reg_build/build.log 2>&1; then
    cat /tmp/reg_build/build.log
    echo "ERROR: Mesa build with -Werror failed" >&2
    exit 1
fi
if grep -iE "(^|[^a-zA-Z0-9_])(warning|error):" /tmp/reg_build/build.log; then
    cat /tmp/reg_build/build.log
    echo "ERROR: Build produced warnings or errors" >&2
    exit 1
fi

BIN_PATH=""
for cand in /tmp/reg_build/engine/ocean_drive; do
    if [[ -x "$cand" ]]; then
        BIN_PATH="$cand"
        break
    fi
done
if [[ -z "$BIN_PATH" ]]; then
    BIN_PATH="$(find /tmp/reg_build/engine -maxdepth 2 -type f -executable ! -name '*.sh' | head -n 1 || true)"
fi
if [[ -z "$BIN_PATH" || ! -x "$BIN_PATH" ]]; then
    echo "ERROR: Could not locate built binary in /tmp/reg_build/engine" >&2
    exit 1
fi
echo "[reg] Built cleanly with 0 warnings: $(basename "$BIN_PATH")"

echo "[reg] 2/4 Rendering Mood 0, 1, 2 into $OUT_REL..."
rm -rf "$OUT_PATH"
export XDG_CACHE_HOME="${XDG_CACHE_HOME:-$APP_PATH/preview/.cache}"
cd /tmp/reg_build/engine
for mood in 0 1 2; do
    mdir="$OUT_PATH/mood$mood"
    mkdir -p "$mdir"
    "$BIN_PATH" --offscreen --screenshots-tour "$mdir" --mood "$mood"
    python3 - "$mdir" <<'PY_CONV'
import sys, glob, os
from PIL import Image
for p in sorted(glob.glob(os.path.join(sys.argv[1], "*.ppm"))):
    Image.open(p).save(p[:-4] + ".png")
    os.remove(p)
PY_CONV
done

echo "[reg] 3/4 Comparing rendered frames against baseline..."
python3 - "$BASE_PATH" "$OUT_PATH" "$MAX_MEAN_DIFF" "$MAX_PIXEL_DIFF" <<'PY_CMP'
import sys, os, glob
from PIL import Image, ImageChops

base_dir = sys.argv[1]
out_dir = sys.argv[2]
max_mean_tol = float(sys.argv[3])
max_px_tol = int(sys.argv[4])

failures = []
checked = 0
worst_mean = 0.0
worst_max = 0

for mood in ["mood0", "mood1", "mood2"]:
    b_mood = os.path.join(base_dir, mood)
    o_mood = os.path.join(out_dir, mood)
    b_files = sorted(glob.glob(os.path.join(b_mood, "*.png")))
    o_files = sorted(glob.glob(os.path.join(o_mood, "*.png")))
    if not b_files:
        failures.append(f"{mood}: missing baseline PNGs in {b_mood}")
        continue
    b_names = [os.path.basename(p) for p in b_files]
    o_names = [os.path.basename(p) for p in o_files]
    if b_names != o_names:
        failures.append(f"{mood}: filename mismatch baseline={b_names} rendered={o_names}")
        continue
    for name in b_names:
        p1 = os.path.join(b_mood, name)
        p2 = os.path.join(o_mood, name)
        im1 = Image.open(p1).convert("RGB")
        im2 = Image.open(p2).convert("RGB")
        if im2.size != im1.size:
            if im1.size[0] * im2.size[1] != im1.size[1] * im2.size[0]:
                failures.append(f"{mood}/{name}: aspect ratio mismatch {im1.size} vs {im2.size}")
                continue
            im2 = im2.resize(im1.size, Image.Resampling.BOX)
        diff = ImageChops.difference(im1, im2)
        extrema = diff.getextrema()
        max_px = max(hi for (_, hi) in extrema)
        hist = diff.histogram()
        total_vals = im1.size[0] * im1.size[1] * 3
        mean_px = sum((i % 256) * c for i, c in enumerate(hist)) / total_vals
        worst_mean = max(worst_mean, mean_px)
        worst_max = max(worst_max, max_px)
        checked += 1
        status = "OK"
        if mean_px > max_mean_tol or max_px > max_px_tol:
            status = "FAIL"
            failures.append(f"{mood}/{name}: mean={mean_px:.6f} (tol {max_mean_tol}), max={max_px} (tol {max_px_tol})")
        print(f"  [{status}] {mood}/{name}: mean_diff={mean_px:.6f}, max_diff={max_px}")

print(f"[reg] Frame summary: checked={checked}, worst_mean={worst_mean:.6f}, worst_max={worst_max}")
if checked == 0 or failures:
    for f in failures:
        print(f"ERROR: {f}", file=sys.stderr)
    sys.exit(1)
PY_CMP

echo "[reg] 4/4 Running & verifying HLS C++17 CSIM test..."
PPM_TO_VERIFY="$CSIM_PATH"
SHA_FILE=""
if [[ -f "/repo/tests/hls/Makefile" ]]; then
    mkdir -p /tmp/reg_build/hardware/hls /tmp/reg_build/tests/hls
    tar -C "/repo/$OVERLAY_REL/hls" \
        --exclude='./prj_*' \
        --exclude='./hls_proj' \
        --exclude='./logs' \
        --exclude='./*.ppm' \
        -cf - . | tar -C /tmp/reg_build/hardware/hls -xf -
    if [[ -d "/repo/$OVERLAY_REL/cpu_reference" ]]; then
        mkdir -p /tmp/reg_build/hardware/cpu_reference
        cp -a "/repo/$OVERLAY_REL/cpu_reference/." /tmp/reg_build/hardware/cpu_reference/
    fi
    tar -C /repo/tests/hls \
        --exclude='./build' \
        -cf - . | tar -C /tmp/reg_build/tests/hls -xf -
    make -C /tmp/reg_build/tests/hls test
    if [[ -f /tmp/reg_build/tests/hls/build/csim_atlas_640x360.ppm ]]; then
        PPM_TO_VERIFY="/tmp/reg_build/tests/hls/build/csim_atlas_640x360.ppm"
    else
        FOUND_PPM="$(find /tmp/reg_build/tests/hls -name 'csim_atlas_640x360.ppm' -type f | head -n 1 || true)"
        if [[ -n "$FOUND_PPM" ]]; then
            PPM_TO_VERIFY="$FOUND_PPM"
        fi
    fi
    if [[ -f /tmp/reg_build/tests/hls/golden_sha256.txt ]]; then
        SHA_FILE="/tmp/reg_build/tests/hls/golden_sha256.txt"
    fi
fi

python3 - "$PPM_TO_VERIFY" "$SHA_FILE" <<'PY_PPM'
import sys, os, hashlib, re
from PIL import Image

path = sys.argv[1]
sha_file = sys.argv[2]
if not os.path.isfile(path):
    print(f"ERROR: Missing CSIM PPM: {path}", file=sys.stderr)
    sys.exit(1)

with open(path, "rb") as f:
    data = f.read()

tokens = []
i = 0
n = len(data)
while len(tokens) < 4 and i < n:
    while i < n and data[i] in b" \t\r\n":
        i += 1
    if i < n and data[i:i+1] == b"#":
        while i < n and data[i:i+1] != b"\n":
            i += 1
        continue
    start = i
    while i < n and data[i] not in b" \t\r\n#":
        i += 1
    if i > start:
        tokens.append(data[start:i].decode("ascii"))

if len(tokens) < 4 or tokens[0] != "P6":
    print(f"ERROR: Invalid PPM header tokens={tokens}", file=sys.stderr)
    sys.exit(1)

w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
if (w, h, maxval) != (640, 360, 255):
    print(f"ERROR: Expected 640x360 maxval 255 P6 PPM, got {w}x{h} maxval {maxval}", file=sys.stderr)
    sys.exit(1)

# Exactly one whitespace byte separates maxval from binary RGB payload
payload_offset = i + 1
payload_len = len(data) - payload_offset
expected_len = 640 * 360 * 3
if payload_len != expected_len:
    print(f"ERROR: PPM payload length {payload_len} != expected {expected_len}", file=sys.stderr)
    sys.exit(1)

im = Image.open(path)
im.load()
if im.size != (640, 360):
    print(f"ERROR: PIL parsed size {im.size} != (640, 360)", file=sys.stderr)
    sys.exit(1)

actual_sha = hashlib.sha256(data).hexdigest()
if sha_file and os.path.isfile(sha_file):
    expected_sha = None
    for line in open(sha_file, "r", encoding="utf-8"):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        m = re.match(r"^([0-9a-fA-F]{64})(?:\s+(.+))?$", line)
        if m:
            fname = m.group(2)
            if fname is None or os.path.basename(fname.strip()) == os.path.basename(path):
                expected_sha = m.group(1).lower()
                break
    if expected_sha is None:
        print(f"ERROR: Could not parse SHA256 for {os.path.basename(path)} from {sha_file}", file=sys.stderr)
        sys.exit(1)
    if actual_sha != expected_sha:
        print(f"ERROR: CSIM PPM SHA256 mismatch: got {actual_sha}, expected {expected_sha}", file=sys.stderr)
        sys.exit(1)
    print(f"  [OK] {path}: P6 640x360 maxval=255 payload={payload_len} bytes sha256={actual_sha[:16]}...")
else:
    print(f"  [OK] {path}: P6 640x360 maxval=255 payload={payload_len} bytes")
PY_PPM

echo "[reg] PASS: all regression checks green."
CONTAINER_EOF
