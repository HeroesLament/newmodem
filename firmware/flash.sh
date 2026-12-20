#!/usr/bin/env bash
# Builds newmodem and writes it, with a boot loader, to the flash of
# an ESP32-S3. Make a copy of the flash first.
# usage: flash.sh PORT [PROGRAM]
set -euo pipefail

main() {
  cd "$(dirname "$0")"
  local port=${1:?usage: flash.sh PORT [PROGRAM]} program=${2:-newmodem}
  local image=target/$program.bin

  # shellcheck disable=SC1090
  source ~/export-esp.sh
  if [[ $program == iron5g-air ]]; then
    cargo build --release --locked --features iron5g-air --bin newmodem
    program=newmodem
  elif [[ $program == iron5g ]]; then
    cargo build --release --locked --features iron5g --bin iron5g
  else
    cargo build --release
  fi

  esptool --chip esp32s3 elf2image --flash-mode dio --flash-freq 80m --flash-size 16MB \
    --output "$image" "target/xtensa-esp32s3-none-elf/release/$program"
  esptool --chip esp32s3 --port "$port" --after watchdog-reset write-flash --flash-mode dio --flash-freq 80m --flash-size 16MB \
    0 esp32s3-bootloader.bin 0x8000 partitions.bin 0x10000 "$image"
}

main "$@"
