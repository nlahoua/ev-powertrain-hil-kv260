#!/bin/bash
# SPDX-License-Identifier: MIT
# Host wrapper (Git Bash / Linux): build + render the screenshot tour in the
# kv260-preview Docker image. Output lands in <project>/preview/<name>/.
#   tools/preview.sh [name] [extra demo args...]
# Build the image once:  docker build -t kv260-preview tools/docker
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME=${1:-latest}
shift || true

# Docker on Windows wants a native path for the bind mount.
if command -v cygpath >/dev/null 2>&1; then
    SRC="$(cygpath -m "$HERE")"
else
    SRC="$HERE"
fi

MSYS_NO_PATHCONV=1 docker run --rm -v "$SRC:/src" kv260-preview \
    bash /src/tools/preview_in_container.sh "/src/preview/$NAME" "$@"
