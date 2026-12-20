#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
DEST="$ROOT/vendor/NoModem"
mkdir -p "$ROOT/vendor"
if [ -d "$DEST/.git" ]; then
    echo "NoModem already present at $DEST"
else
    git clone --depth 1 https://github.com/jonathanmuller/NoModem.git "$DEST"
fi
