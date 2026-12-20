#!/usr/bin/env bash
# Builds the timing program and runs it on an ESP32-S3 from memory. Flash is
# not touched: reset the board to get its own firmware back.
# usage: run.sh PORT [test|search|pairs]
set -euo pipefail
cd "$(dirname "$0")"
port=${1:?usage: run.sh PORT [test|search|pairs]}

# shellcheck disable=SC1090
source ~/export-esp.sh
cargo build --release --features "${2:-test}"
esptool --chip esp32s3 elf2image --output target/bench.bin \
  target/xtensa-esp32s3-none-elf/release/newmodem-bench
# load-ram only works with the boot loader itself, not esptool's stub.
esptool --chip esp32s3 --port "$port" --no-stub --after no-reset load-ram target/bench.bin
