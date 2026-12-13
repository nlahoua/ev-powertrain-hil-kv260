#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
set -euo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DIST_DIR="$PKG_DIR/dist"
BIT_FILE="$(readlink -f "$PKG_DIR/../build/vivado/ocean_drive_filters.bit")"

mkdir -p "$DIST_DIR"
cp -f "$PKG_DIR/shell.json" "$DIST_DIR/shell.json"

# 1. Convert .bit -> .bit.bin (required by Linux fpga_manager)
if [ -f "$BIT_FILE" ]; then
    (cd "$PKG_DIR" && bootgen -arch zynqmp -image bit.bif -process_bitstream bin -w)
    if [ -f "$(dirname "$BIT_FILE")/ocean_drive_filters.bit.bin" ]; then
        mv -f "$(dirname "$BIT_FILE")/ocean_drive_filters.bit.bin" "$DIST_DIR/ocean-drive-filters.bit.bin"
    elif [ -f "$PKG_DIR/ocean_drive_filters.bit.bin" ]; then
        mv -f "$PKG_DIR/ocean_drive_filters.bit.bin" "$DIST_DIR/ocean-drive-filters.bit.bin"
    fi
else
    echo "WARN: $BIT_FILE not found yet; skipping .bit.bin step." >&2
fi

# 2. Compile Device Tree Overlay (.dtsi -> .dtbo)
dtc -@ -I dts -O dtb -o "$DIST_DIR/ocean-drive-filters.dtbo" "$PKG_DIR/ocean-drive-filters.dtsi"
echo "OK: Ubuntu xmutil package prepared in $DIST_DIR"
ls -la "$DIST_DIR"
