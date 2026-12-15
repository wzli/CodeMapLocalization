#!/usr/bin/env bash
# Build real ESP32-CAM firmware or run FreeRTOS + esp-dsp self-tests on emulated ESP32 (QEMU).
# Uses native ESP-IDF if active, otherwise runs cleanly inside podman (docker.io/espressif/idf:v5.4).
set -euo pipefail

MODE="${1:-build}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IDF_IMAGE="${IDF_IMAGE:-docker.io/espressif/idf:v5.4}"

run_idf_script() {
    if command -v idf.py >/dev/null 2>&1; then
        (cd "$REPO_ROOT/esp32" && bash -s)
    else
        podman run --rm -i --security-opt label=disable \
            -v "$REPO_ROOT:/work" -w /work/esp32 \
            "$IDF_IMAGE" bash -s
    fi
}

case "$MODE" in
    build)
        echo "=== Building production ESP32-CAM firmware (xtensa-esp32, ESP-IDF) ==="
        run_idf_script <<'EOF'
set -euo pipefail
if [ ! -f build/sdkconfig ]; then
    idf.py -B build -D SDKCONFIG=build/sdkconfig -D SDKCONFIG_DEFAULTS=sdkconfig.defaults set-target esp32
fi
idf.py -B build -D SDKCONFIG=build/sdkconfig -D SDKCONFIG_DEFAULTS=sdkconfig.defaults build
idf.py -B build size
idf.py -B build size-components
EOF
        ;;
    qemu)
        echo "=== Building & running ESP32 FreeRTOS + esp-dsp self-test in QEMU ==="
        run_idf_script <<'EOF'
set -euo pipefail
if [ ! -f build-qemu/sdkconfig ]; then
    idf.py -B build-qemu -D SDKCONFIG=build-qemu/sdkconfig -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.qemu" set-target esp32
fi
idf.py -B build-qemu -D SDKCONFIG=build-qemu/sdkconfig -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.qemu" build
idf.py -B build-qemu size
esptool.py --chip esp32 merge_bin --fill-flash-size 4MB -o build-qemu/flash_image.bin \
    --flash_mode dio --flash_size 4MB \
    0x1000 build-qemu/bootloader/bootloader.bin \
    0x8000 build-qemu/partition_table/partition-table.bin \
    0x10000 build-qemu/codemap_localization_v2.bin
python3 - <<'PY'
import subprocess, sys, time
p = subprocess.Popen(
    ["qemu-system-xtensa", "-nographic", "-machine", "esp32",
     "-drive", "file=build-qemu/flash_image.bin,if=mtd,format=raw",
     "-serial", "mon:stdio"],
    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace"
)
t0, ok = time.time(), False
for line in p.stdout:
    sys.stdout.write(line); sys.stdout.flush()
    if "ALL ESP32 QEMU TESTS PASSED" in line:
        ok = True; break
    if "ESP32 QEMU TESTS FAILED" in line or time.time() - t0 > 45:
        break
p.terminate()
try: p.wait(timeout=3)
except Exception: p.kill()
sys.exit(0 if ok else 1)
PY
EOF
        ;;
    *)
        echo "Usage: $0 [build|qemu]" >&2
        exit 1
        ;;
esac
