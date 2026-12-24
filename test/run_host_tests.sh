#!/usr/bin/env bash
# Compile and run all pure-logic host unit tests. No ESP-IDF required — the
# modules under test (jam_core, detect_core, decoys_awdl, decoys_thread,
# tracker_id) are deliberately free of FreeRTOS / esp_* so they build on a plain
# host compiler. Exits non-zero if any suite fails to build or fails a check.
#
#   ./test/run_host_tests.sh            # uses cc
#   CC=gcc ./test/run_host_tests.sh     # override the compiler
set -u

cd "$(dirname "$0")/.."

CC="${CC:-cc}"
CFLAGS="-Wall -Wextra -Werror -std=c11 -Imain"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT

fail=0
one() {
    name="$1"; shift
    if ! $CC $CFLAGS "$@" -lm -o "$OUT/$name" 2>"$OUT/$name.log"; then
        echo "BUILD FAIL: $name"
        cat "$OUT/$name.log"
        : >"$OUT/failed"
    elif "$OUT/$name" >"$OUT/$name.out" 2>&1; then
        echo "PASS: $name  ($(tail -1 "$OUT/$name.out"))"
    else
        echo "FAIL: $name"
        cat "$OUT/$name.out"
        : >"$OUT/failed"
    fi
}
# Six suites at a time; each prints its result in one piece.
run() {
    while [ "$(jobs -rp | wc -l)" -ge 6 ]; do sleep 0.05; done
    { r="$(one "$@")"; printf '%s\n' "$r"; } &
}

run awdl    test/awdl_build_test.c   main/decoys_awdl.c
run thread  test/thread_build_test.c main/decoys_thread.c
run tracker test/tracker_id_test.c   main/tracker_id.c
run detect  -O2 test/detect_core_test.c  main/detect_core.c main/sentinel_proto.c
run place   test/place_core_test.c   main/place_core.c
run find    test/find_core_test.c    main/find_core.c
run near    test/near_core_test.c    main/near_core.c main/alert_core.c main/jam_core.c
run ring    test/ring_core_test.c    main/ring_core.c
run jam     -O2 test/jam_core_test.c main/jam_core.c   # hours of simulated air
run evlog   test/event_log_test.c    main/event_log.c main/recorder_id.c main/drone_detect.c main/sentinel_proto.c
run fprint  test/fingerprint_test.c  main/fingerprint.c
run persona test/persona_test.c      main/persona.c
run swplan  test/swarm_plan_test.c   main/swarm_plan.c
run chanpl  test/chan_plan_test.c    main/chan_plan.c
run locate  test/locate_test.c       main/locate.c
run alert   test/alert_core_test.c   main/alert_core.c main/jam_core.c
run compan  test/companion_core_test.c main/companion_core.c main/alert_core.c
run sentpr  test/sentinel_proto_test.c main/sentinel_proto.c
run ltegrd  -O2 test/lte_guard_test.c    main/lte_guard.c main/sentinel_proto.c
run walk    -O2 test/walk_rec_test.c main/walk_rec.c main/detect_core.c main/jam_core.c main/lte_guard.c \
    main/sentinel_proto.c main/event_log.c main/recorder_id.c main/drone_detect.c
run webcore test/web_core_test.c     main/web_core.c main/locate.c main/event_log.c main/recorder_id.c main/drone_detect.c main/sentinel_proto.c
run airarb  test/airtime_arb_test.c  main/airtime_arb.c
run drone   test/drone_detect_test.c main/drone_detect.c main/sentinel_proto.c
run tech    test/tech_sensor_test.c  main/tech_sensor.c main/tracker_id.c main/drone_detect.c main/sentinel_proto.c
run recid   test/recorder_id_test.c  main/recorder_id.c
run cfocore -O2 test/cfo_core_test.c     main/cfo_core.c
run pcaprng test/pcap_ring_test.c    main/pcap_ring.c
run spec    -O2 -Wframe-larger-than=2048 test/spec_core_test.c main/spec_core.c
run sdrtx   test/sdr_tx_core_test.c  main/sdr_tx_core.c main/cfo_core.c
run owndec  test/own_decoys_test.c   main/own_decoys.c
mkdir -p "$OUT/idf/freertos" "$OUT/idf/soc"
for h in freertos/FreeRTOS freertos/task esp_log esp_random esp_wifi esp_netif esp_event esp_err sdkconfig soc/soc_caps; do
    : >"$OUT/idf/$h.h"   # the test itself declares what the Wi-Fi task calls
done
run decwifi -I"$OUT/idf" test/decoys_wifi_test.c main/decoys_awdl.c main/persona.c main/swarm_plan.c \
    main/chan_plan.c main/airtime_arb.c
run ltesch  test/lte_sched_test.c    sentinel_s3/main/lte_sched.c
run vtx     -O2 test/vtx_core_test.c sentinel_s3/main/vtx_core.c main/spec_core.c main/drone_detect.c
run ltescg  -O2 -flto test/lte_scan_guard_test.c sentinel_s3/main/lte_sched.c main/lte_guard.c main/sentinel_proto.c   # weeks of simulated scans

wait
[ -e "$OUT/failed" ] && fail=1

if ! command -v node >/dev/null 2>&1; then
    echo "SKIP: webui (node not found)"
elif node test/webui_escape_test.js >"$OUT/webui.out" 2>&1; then
    echo "PASS: webui  ($(tail -1 "$OUT/webui.out"))"
else
    echo "FAIL: webui"
    cat "$OUT/webui.out"
    fail=1
fi

echo
if [ "$fail" -ne 0 ]; then
    echo "SOME HOST TESTS FAILED"
    exit 1
fi
echo "ALL HOST TESTS PASSED"
