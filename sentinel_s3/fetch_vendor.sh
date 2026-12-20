#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
DEST="$ROOT/vendor/NoModem"
NOMODEM_REV="c47d28d62d4e1b0a96826e987c8fd857d81acecb"

mkdir -p "$ROOT/vendor"
if [ -d "$DEST/.git" ]; then
    echo "NoModem already present at $DEST"
else
    git init "$DEST"
    git -C "$DEST" remote add origin https://github.com/jonathanmuller/NoModem.git
    git -C "$DEST" fetch --depth 1 origin "$NOMODEM_REV"
    git -C "$DEST" checkout --detach FETCH_HEAD
fi
