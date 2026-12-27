#!/bin/bash
# Native probes on the real source. Usage: tests/run.sh [probe args]   (needs Docker, gcc:12+)
set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; M="$ROOT"; command -v cygpath >/dev/null && M="$(cygpath -w "$ROOT")"
IMG="${JX_GCC:-gcc:13-bookworm}"
MSYS_NO_PATHCONV=1 docker run --rm --entrypoint sh -v "$M:/r" "$IMG" -c \
  "cd /r && gcc -O2 -ffast-math -std=gnu11 -Wall -Wno-unused-function -DSRC='\"../src/dsp/jx-move.c\"' tests/probe.c -lm -o /tmp/p && /tmp/p $*"
