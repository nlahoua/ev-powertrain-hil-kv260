#!/bin/bash
# SPDX-License-Identifier: MIT
# Runs inside the kv260-preview container: builds the demo against Mesa in a
# scratch directory (keeps the source tree free of x86 objects) and renders the
# screenshot tour offscreen. Usage: preview_in_container.sh <outdir> [demo args]
set -euo pipefail
OUT=${1:-/src/preview}
shift || true

rm -rf /tmp/b && mkdir -p /tmp/b
cp /src/*.c /src/*.h /src/Makefile /tmp/b/
if ! make -C /tmp/b PLATFORM=mesa -j"$(nproc)" >/tmp/b/build.log 2>&1; then
    cat /tmp/b/build.log
    exit 1
fi
grep -E "warning|error" /tmp/b/build.log || true

mkdir -p "$OUT"
export XDG_CACHE_HOME="${XDG_CACHE_HOME:-/src/preview/.cache}"
cd /tmp/b
./ocean_drive --offscreen --screenshots-tour "$OUT" "$@"

python3 - "$OUT" <<'EOF'
import sys, glob, os
from PIL import Image
for p in sorted(glob.glob(os.path.join(sys.argv[1], "*.ppm"))):
    Image.open(p).save(p[:-4] + ".png")
    os.remove(p)
EOF
