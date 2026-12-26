#!/usr/bin/env bash
# Compile and run the pure ATT/GATT/SMP host tests in ble_peripheral_host_test.c.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
CC="${CC:-clang}"
BIN="$(mktemp "${TMPDIR:-/tmp}/ble_peripheral_host_test.XXXXXX")"
trap 'rm -f "$BIN"' EXIT

CFLAGS=(-std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 -g)
if "$CC" "${CFLAGS[@]}" -fsanitize=address,undefined \
    -o "$BIN" "$HERE/ble_peripheral_host_test.c" 2>/dev/null; then
    echo "running $BIN with ASan/UBSan"
else
    "$CC" "${CFLAGS[@]}" -o "$BIN" "$HERE/ble_peripheral_host_test.c"
    echo "running $BIN (sanitizers unavailable)"
fi
"$BIN"
