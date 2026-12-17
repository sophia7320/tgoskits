#!/usr/bin/env bash
# Build the static RV32 BLE peripheral test app and an EXTRA rootfs overlay.
#
# Usage: build-ble-rootfs.sh <userland-dir> <work-dir> [output-rootfs]
# The overlay (work-dir/extra) contains:
#   bin/ble-peripheral  static RV32 executable
#   init                rootfs init script that starts the app before the shell
set -euo pipefail

USERLAND="${1:?usage: build-ble-rootfs.sh <userland-dir> <work-dir> [output-rootfs]}"
WORK="${2:?usage: build-ble-rootfs.sh <userland-dir> <work-dir> [output-rootfs]}"
OUT="${3:-}"
HERE="$(cd "$(dirname "$0")" && pwd)"

mkdir -p "$WORK/extra/bin"
clang --target=riscv32-unknown-elf -march=rv32imac -mabi=ilp32 -O2 \
    -ffreestanding -fno-builtin -fno-stack-protector -fno-pic -nostdlib \
    -static -fuse-ld=lld -mno-relax -Wl,--no-relax \
    -Wl,-T,"$HERE/ble_linker.ld" -Wl,--build-id=none \
    -o "$WORK/extra/bin/ble-peripheral" "$HERE/ble_peripheral.c"
chmod 755 "$WORK/extra/bin/ble-peripheral"

cat > "$WORK/extra/init" <<'INIT'
#!/bin/sh
export HOME=/root
export PATH=/bin:/sbin:/usr/bin:/usr/sbin
export PS1='~ # '
echo STARRY_RV32_BOARD_INIT_PASSED
/bin/ble-peripheral &
exec /bin/sh
INIT
chmod 755 "$WORK/extra/init"

if [ -n "$OUT" ]; then
    "$HERE/make-ext2-rootfs.sh" "$USERLAND" "$OUT" 0x200000 "$WORK/extra"
fi
