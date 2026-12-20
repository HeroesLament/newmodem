#!/usr/bin/env bash
# Has a LibreSDR repeat two frames of the cell for 8 s while the phone on the
# PLC finds the cell and reads its SIB1 with its own radio, again and again.
# The LibreSDR needs frames.bin (`air frames`) and play.exs in /data/newmodem.
# usage: camp.sh SERIAL_PORT TRANSMITTER ROUNDS
set -euo pipefail

readonly LOG=target/camp-play.log

main() {
  cd "$(dirname "$0")/../.."
  cargo build --quiet --release -p newmodem-lab --bin air
  local port=${1:?usage: camp.sh SERIAL_PORT TRANSMITTER ROUNDS}
  local transmitter=$2 rounds=$3 i
  ssh -o ConnectTimeout=5 "nerves@$transmitter" \
    'Application.put_env(:newmodem, :play, :frames); Application.put_env(:newmodem, :play_ms, 8000); Code.eval_file("/data/newmodem/play.exs"); :ok' \
    > "$LOG" 2>&1 &
  for ((i = 0; i < 300; i++)); do
    if grep -qE 'ON THE AIR|FAILED' "$LOG"; then break; fi
    sleep 0.2
  done
  target/release/air camp "$port" "$rounds" || true
  wait
  # The last lines say that the transmitter is off again.
  tail -8 "$LOG"
}

main "$@"
