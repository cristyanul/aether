#!/usr/bin/env bash
# Developer check, needs Docker: builds tools/s3_core_test for the ESP32-S3 and runs it in Espressif's QEMU.
# Passes only when the app prints its OK line. Leaves nothing in the repo.
set -u

repo=$(cd "$(dirname "$0")/.." && pwd)
out=$(mktemp -d) || exit 1
trap 'rm -rf "$out"' EXIT

docker run --rm --memory=4g --cpus=4 -v "$repo:/repo:ro" -v "$out:/out" espressif/idf:v6.1.1 bash -c '
    # The container writes /out as root: on Linux the host could not remove that itself.
    trap "rm -rf /out/build /out/sdkconfig* /out/build.log /out/flash.bin" EXIT
    idf.py -C /repo/tools/s3_core_test -B /out/build -D SDKCONFIG=/out/sdkconfig -D IDF_TARGET=esp32s3 build \
        >/out/build.log 2>&1 || { grep -E "error|warning:" /out/build.log | head -30; tail -5 /out/build.log; exit 1; }
    cd /out/build && esptool --chip esp32s3 merge-bin --pad-to-size 4MB -o /out/flash.bin @flash_args >/dev/null || exit 1
    # -icount makes the cycle counter count instructions; the app ends QEMU through semihosting.
    timeout 300 /opt/esp/tools/qemu-xtensa/*/qemu/bin/qemu-system-xtensa -machine esp32s3 -icount shift=0 \
        -semihosting -nographic -drive file=/out/flash.bin,if=mtd,format=raw </dev/null
' 2>&1 | tee "$out/run.log"

if grep -q '^S3_CORE_TEST OK' "$out/run.log"; then
    echo "PASS: s3_core_test"
else
    echo "FAIL: s3_core_test"
    exit 1
fi
