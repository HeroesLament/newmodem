#!/usr/bin/env bash
# Has one LibreSDR repeat the cell for 8 s while the PLC follows it by itself
# and other LibreSDRs record it, then tells how far apart their crystals are.
# With WHAT=gains the PLC compares gains instead.
# usage: measure.sh SERIAL_PORT TRANSMITTER LISTENER...
set -euo pipefail

readonly DIR=/data/newmodem
readonly LOGS=target/measure

# Runs one of the scripts on a board: on_board ADDRESS SETTING VALUE SCRIPT
on_board() {
  ssh -o ConnectTimeout=5 "nerves@$1" \
    "Application.put_env(:newmodem, :$2, $3); Code.eval_file(\"$DIR/$4\"); :ok"
}

# Waits up to 60 s for a line in a file: wait_for TEXT FILE
wait_for() {
  local i
  for ((i = 0; i < 300; i++)); do
    if grep -q "$1" "$2" 2>/dev/null; then return; fi
    if grep -q FAILED "$2" 2>/dev/null; then break; fi
    sleep 0.2
  done
  echo "no '$1' in $2:" >&2
  tail -20 "$2" >&2
  return 1
}

main() {
  cd "$(dirname "$0")/../.."
  cargo build --quiet --release -p newmodem-lab --bin air
  local port=${1:?usage: measure.sh SERIAL_PORT TRANSMITTER LISTENER...}
  local transmitter=$2
  shift 2
  local board
  rm -rf "${LOGS:?}"
  mkdir -p "$LOGS"

  # Once for getting ready, which takes a while the first time.
  for board in "$@"; do
    on_board "$board" hear_s 0 hear.exs > "$LOGS/ready-$board" 2>&1 &
  done
  for board in "$@"; do wait_for DONE "$LOGS/ready-$board"; done
  for board in "$@"; do
    on_board "$board" hear_s 10 hear.exs > "$LOGS/hear-$board" 2>&1 &
  done
  for board in "$@"; do wait_for LISTENING "$LOGS/hear-$board"; done

  on_board "$transmitter" play_ms 8000 play.exs > "$LOGS/play" 2>&1 &
  wait_for 'ON THE AIR' "$LOGS/play"
  target/release/air "${WHAT:-follow}" "$port" || true
  wait_for afterwards "$LOGS/play"
  grep -A3 afterwards "$LOGS/play"

  for board in "$@"; do
    wait_for DONE "$LOGS/hear-$board"
    grep -E 'recordings|holes' "$LOGS/hear-$board" || true
    mkdir -p "$LOGS/$board"
    sftp -q -b - "nerves@$board" <<< "get /tmp/heard/* $LOGS/$board/" > /dev/null
    echo "== $board"
    target/release/air offsets -10 2489000000 "$LOGS/$board"/*.bin | cut -c1-150 || true
  done
}

main "$@"
