#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Repository hygiene scanner for Ocean Drive KV260.
# Checks tracked (or exported) files for secrets, generic private IPs/host paths,
# and optionally externalized private patterns (never stored in versioned files).
#
# Usage:
#   tools/check_brand_and_secrets.sh [--scope ci|public-allowlist] [--strict-public]
#                                    [--allowlist PATH] [--private-patterns PATH]
#                                    [--root DIR]

set -euo pipefail

SCRIPT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT_DIR="$SCRIPT_ROOT"
SCOPE="ci"
STRICT_PUBLIC=0
ALLOWLIST_PATH="${OD_ALLOWLIST_FILE:-}"
PRIVATE_PATTERNS_ARG=""

usage() {
    cat <<'USAGE'
Usage: tools/check_brand_and_secrets.sh [OPTIONS]
  --scope ci|public-allowlist   File collection mode (default: ci)
  --strict-public               Enable strict public mode
  --allowlist PATH              Path to public allowlist file
  --private-patterns PATH       Path to external private regex file
  --root DIR                    Repository/export root directory to scan
  -h, --help                    Show this help message
USAGE
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --scope)
            SCOPE="${2:?missing value for --scope}"
            shift 2
            ;;
        --strict-public)
            STRICT_PUBLIC=1
            shift
            ;;
        --allowlist)
            ALLOWLIST_PATH="${2:?missing value for --allowlist}"
            shift 2
            ;;
        --private-patterns)
            PRIVATE_PATTERNS_ARG="${2:?missing value for --private-patterns}"
            shift 2
            ;;
        --root)
            ROOT_DIR="$(cd "${2:?missing value for --root}" && pwd)"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "ERROR: Unknown argument: $1" >&2
            exit 2
            ;;
    esac
done

if [[ "$SCOPE" != "ci" && "$SCOPE" != "public-allowlist" ]]; then
    echo "ERROR: Invalid --scope '$SCOPE' (expected 'ci' or 'public-allowlist')" >&2
    exit 2
fi

if [[ "$SCOPE" == "public-allowlist" ]]; then
    STRICT_PUBLIC=1
    if [[ -z "$ALLOWLIST_PATH" ]]; then
        echo "ERROR: --scope public-allowlist requires --allowlist PATH or OD_ALLOWLIST_FILE" >&2
        exit 2
    fi
fi

PYTHON_BIN=""
for cand in python3 python; do
    if command -v "$cand" >/dev/null 2>&1 && "$cand" -c "import sys" >/dev/null 2>&1; then
        PYTHON_BIN="$cand"
        break
    fi
done
if [[ -z "$PYTHON_BIN" ]]; then
    echo "ERROR: Python 3 interpreter (python3/python) not found" >&2
    exit 2
fi

abs_file_path() {
    local p="$1"
    local dir
    dir="$(cd "$(dirname "$p")" && pwd)"
    printf '%s/%s\n' "$dir" "$(basename "$p")"
}

to_py_path() {
    if command -v cygpath >/dev/null 2>&1; then
        cygpath -m "$1"
    else
        printf '%s\n' "$1"
    fi
}

PRIVATE_MODE="none"
PRIVATE_PATH_ARG=""

if [[ -n "$PRIVATE_PATTERNS_ARG" ]]; then
    if [[ ! -f "$PRIVATE_PATTERNS_ARG" ]]; then
        echo "ERROR: Private patterns file not found: $PRIVATE_PATTERNS_ARG" >&2
        exit 2
    fi
    PRIVATE_MODE="file"
    PRIVATE_PATH_ARG="$(to_py_path "$(abs_file_path "$PRIVATE_PATTERNS_ARG")")"
elif [[ -n "${OD_PRIVATE_PATTERNS_FILE:-}" ]]; then
    if [[ ! -f "$OD_PRIVATE_PATTERNS_FILE" ]]; then
        echo "ERROR: OD_PRIVATE_PATTERNS_FILE not found: $OD_PRIVATE_PATTERNS_FILE" >&2
        exit 2
    fi
    PRIVATE_MODE="file"
    PRIVATE_PATH_ARG="$(to_py_path "$(abs_file_path "$OD_PRIVATE_PATTERNS_FILE")")"
elif [[ -n "${OD_PRIVATE_PATTERNS:-}" ]]; then
    PRIVATE_MODE="env"
fi

if [[ -n "$ALLOWLIST_PATH" && -f "$ALLOWLIST_PATH" ]]; then
    ALLOWLIST_PATH="$(abs_file_path "$ALLOWLIST_PATH")"
fi

cd "$ROOT_DIR"

# Collect candidate files (Git-tracked files in repo; full exported tree when detached without .git).
collect_files_ci() {
    if [[ -e "$ROOT_DIR/.git" ]] && command -v git >/dev/null 2>&1; then
        git -C "$ROOT_DIR" ls-files
    else
        find . -type f ! -path './.git/*' | sed 's|^\./||' | sort
    fi
}

collect_files_allowlist() {
    if [[ ! -f "$ALLOWLIST_PATH" ]]; then
        echo "ERROR: Allowlist not found: $ALLOWLIST_PATH" >&2
        exit 2
    fi
    local root_py
    local allow_py
    root_py="$(to_py_path "$ROOT_DIR")"
    allow_py="$(to_py_path "$ALLOWLIST_PATH")"
    "$PYTHON_BIN" - "$root_py" "$allow_py" <<'PY_ALLOW'
import fnmatch, pathlib, shutil, subprocess, sys

root = pathlib.Path(sys.argv[1])
allow_path = pathlib.Path(sys.argv[2])

patterns = []
for raw in allow_path.read_text(encoding="utf-8").splitlines():
    line = raw.strip()
    if not line or line.startswith("#"):
        continue
    patterns.append(line)

if shutil.which("git") and (root / ".git").exists():
    res = subprocess.run(["git", "-C", str(root), "ls-files"], capture_output=True, text=True, check=True)
    candidates = [p for p in res.stdout.splitlines() if p]
else:
    candidates = [
        p.relative_to(root).as_posix()
        for p in sorted(root.rglob("*"))
        if p.is_file() and not p.relative_to(root).as_posix().startswith(".git/")
    ]

def match_glob(path_str: str, pat: str) -> bool:
    if "**" in pat:
        prefix = pat.split("**", 1)[0]
        return path_str.startswith(prefix)
    return fnmatch.fnmatchcase(path_str, pat)

for p in candidates:
    if any(match_glob(p, pat) for pat in patterns):
        print(p)
PY_ALLOW
}

if [[ "$SCOPE" == "public-allowlist" ]]; then
    mapfile -t TARGET_FILES < <(collect_files_allowlist | tr -d '\r')
else
    mapfile -t TARGET_FILES < <(collect_files_ci | tr -d '\r')
fi

if [[ ${#TARGET_FILES[@]} -eq 0 ]]; then
    echo "ERROR: No target files found for scope '$SCOPE'" >&2
    exit 1
fi

"$PYTHON_BIN" - "$SCOPE" "$STRICT_PUBLIC" "$PRIVATE_MODE" "$PRIVATE_PATH_ARG" "${TARGET_FILES[@]}" <<'PY_SCAN'
import os
import pathlib
import re
import sys

scope = sys.argv[1]
strict_public = sys.argv[2] == "1"
private_mode = sys.argv[3]
private_path_arg = sys.argv[4]
files = sys.argv[5:]

BINARY_EXTS = {
    ".png", ".jpg", ".jpeg", ".gif", ".ppm", ".mp4",
    ".o", ".ko", ".dtbo", ".bin", ".bit", ".pyc",
}

# scanner-pattern definitions (excluded from self-scan via marker)
SECRET_PATTERNS = [
    ("private_key", re.compile(r"BEGIN\s+(?:[A-Z0-9]+\s+)?PRIVATE\s+KEY")),  # scanner-pattern
    ("github_token", re.compile(r"(?:ghp_|github_pat_)[A-Za-z0-9_]{10,}")),  # scanner-pattern
    ("google_api_key", re.compile(r"AIza[0-9A-Za-z_-]{10,}")),  # scanner-pattern
    ("aws_access_key", re.compile(r"AKIA[0-9A-Z]{12,}")),  # scanner-pattern
    ("slack_token", re.compile(r"xox[baprs]-[0-9A-Za-z-]{10,}")),  # scanner-pattern
    ("hardcoded_secret", re.compile(r"""(?:password|passwd|api_key|secret_key|auth_token)\s*[:=]\s*["'][^"']{6,}["']""", re.I)),  # scanner-pattern
]

GENERIC_PRIVACY_PATTERNS = [
    ("private_ip_192_168", re.compile(r"192\.168\.")),  # scanner-pattern
    ("windows_users_path", re.compile(r"C:(?:\\|/)Users(?:\\|/)", re.I)),  # scanner-pattern
]

private_patterns = []
if private_mode == "file":
    raw_lines = pathlib.Path(private_path_arg).read_text(encoding="utf-8").splitlines()
    for idx, raw_line in enumerate(raw_lines, start=1):
        pat = raw_line.strip()
        if not pat or pat.startswith("#"):
            continue
        private_patterns.append((idx, re.compile(pat, re.I)))
elif private_mode == "env":
    raw_lines = os.environ.get("OD_PRIVATE_PATTERNS", "").splitlines()
    for idx, raw_line in enumerate(raw_lines, start=1):
        pat = raw_line.strip()
        if not pat or pat.startswith("#"):
            continue
        private_patterns.append((idx, re.compile(pat, re.I)))

generic_hits = []
private_hits = []
scanned = 0

for rel in files:
    p = pathlib.Path(rel)
    if not p.is_file() or p.suffix.lower() in BINARY_EXTS:
        continue
    raw = p.read_bytes()
    if b"\x00" in raw[:4096]:
        continue
    scanned += 1
    text = raw.decode("utf-8", errors="replace")

    for lineno, line in enumerate(text.splitlines(), start=1):
        if rel == "tools/check_brand_and_secrets.sh" and "# scanner-pattern" in line:
            continue

        for rule, rx in SECRET_PATTERNS:
            if rx.search(line):
                generic_hits.append((rel, lineno, rule))

        for rule, rx in GENERIC_PRIVACY_PATTERNS:
            if rx.search(line):
                generic_hits.append((rel, lineno, rule))

        for idx, rx in private_patterns:
            if rx.search(line):
                private_hits.append((idx, rel, lineno))

print(
    f"[hygiene] Scanned {scanned} files "
    f"(scope={scope}, strict_public={strict_public}, private_patterns={len(private_patterns)})"
)

total_hits = len(generic_hits) + len(private_hits)
if total_hits:
    for rel, lineno, rule in generic_hits:
        print(f"  [FAIL] {rel}:{lineno} [{rule}]", file=sys.stderr)
    for idx, rel, lineno in private_hits:
        print(f"  [FAIL] private pattern #{idx} in {rel}:{lineno}", file=sys.stderr)
    print(f"[hygiene] FAILED: {total_hits} violation(s) found.", file=sys.stderr)
    sys.exit(1)

print("[hygiene] PASS: zero forbidden brand, private path/IP, or secret hits.")
PY_SCAN
