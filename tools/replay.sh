#!/bin/sh
# Replays a walk recording through the detection cores of this source tree. Needs a C compiler.
#   tools/replay.sh FILE [--persist N] [--close DBM] [--scene MS]
set -eu
repo=$(cd "$(dirname "$0")/.." && pwd)
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
m=$repo/main
"${CC:-cc}" -std=c11 -O1 -I"$m" "$repo/tools/replay.c" "$m/walk_rec.c" "$m/detect_core.c" "$m/jam_core.c" \
    "$m/lte_guard.c" "$m/sentinel_proto.c" "$m/event_log.c" "$m/recorder_id.c" "$m/drone_detect.c" -lm -o "$out/replay"
"$out/replay" "$@"
