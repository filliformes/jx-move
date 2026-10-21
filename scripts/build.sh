#!/bin/bash
set -e
MODULE_ID="jx-move"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$SCRIPT_DIR/.."

# On Windows (Git-Bash/MSYS) Docker needs Windows-style paths. cygpath -w
# converts /c/Users/... -> C:\Users\...; on Linux/mac cygpath is absent so we
# fall back to the POSIX path unchanged.
winpath() {
  if command -v cygpath >/dev/null 2>&1; then cygpath -w "$1"; else printf '%s' "$1"; fi
}
CTX="$(winpath "$SCRIPT_DIR")"
MNT="$(winpath "$ROOT")"

# MSYS_NO_PATHCONV=1 stops MSYS mangling the ':' in the -v argument.
MSYS_NO_PATHCONV=1 docker build -t schwung-jxmove-builder "$CTX" || { echo "docker build failed"; exit 1; }

mkdir -p "$ROOT/dist/$MODULE_ID"

MSYS_NO_PATHCONV=1 docker run --rm \
  -v "$MNT:/build" \
  schwung-jxmove-builder \
  aarch64-linux-gnu-gcc \
    -O2 -shared -fPIC -ffast-math \
    -o "/build/dist/$MODULE_ID/dsp.so" \
    "/build/src/dsp/$MODULE_ID.c" \
    -lm || { echo "compile failed"; exit 1; }

cp "$ROOT/src/module.json" "$ROOT/dist/$MODULE_ID/"
[ -f "$ROOT/src/help.json" ] && cp "$ROOT/src/help.json" "$ROOT/dist/$MODULE_ID/"
tar -czf "$ROOT/dist/$MODULE_ID-module.tar.gz" -C "$ROOT/dist" "$MODULE_ID/"
echo "Built: dist/$MODULE_ID-module.tar.gz"
