#!/usr/bin/env bash
# Build and run the host-side unit tests for the ESP32-S31 BLE and Wi-Fi tools.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
OUT="${1:-$REPO/target/esp32s31-host-tests}"
CC="${CC:-cc}"
CFLAGS=(-std=c11 -O2 -Wall -Wextra -Werror)

mkdir -p "$OUT"

"$CC" "${CFLAGS[@]}" -o "$OUT/ble_peripheral_host_test" \
    "$HERE/ble_peripheral_host_test.c"
"$OUT/ble_peripheral_host_test"

"$CC" "${CFLAGS[@]}" -o "$OUT/wifi_setup_host_test" \
    "$HERE/wifi_setup_host_test.c"
"$OUT/wifi_setup_host_test"
