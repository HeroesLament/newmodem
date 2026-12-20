# Iron5G UE on the ESP32-S3

## On air with the board's radio

The `iron5g-air` feature builds the existing `newmodem` firmware with
[AirNas](src/air.rs). It runs Iron5G's `UeNas` for 5G-AKA, NAS security,
registration, IPv4 session establishment and access key derivation.
The [on-air loop](../../firmware/src/phone.rs) uses the board's `Own` radio
and newmodem's PHY, MAC, RLC, PDCP and RRC. The cell controls the grants.
The 15 kHz radio clock advances NAS timers in milliseconds. The allocator
uses PSRAM after the sample and transmit buffers and the program shadow.

This profile uses a lab SIM with a two-digit MNC, a fresh simulated USIM
sequence counter per connection, DNN `internet` and slice SST 1. The original
phone remains the default. The fixed-block `UeModem` simulation is separate
from the on-air profile.

From the repository root with the [ESP toolchain](../../README.md#the-firmware)
loaded, build without flashing or transmitting.

```sh
(cd firmware && cargo build --release --locked --features iron5g-air --bin newmodem)
```

For a board test, back up flash and use an authorized lab cell. The second
command below makes the board transmit. Leave `NEWMODEM_SIM` unset when
building for USB provisioning. As in the original firmware, embedding a SIM
enables autonomous transmission after boot.

```sh
env -u NEWMODEM_SIM firmware/flash.sh "$PORT" iron5g-air
cargo run --release --features zmq --bin newmodem -- board "$PORT" "$SIM_FILE" "$PING_ADDRESS"
```

Check the reported cell, registration, address, returned pings and remaining
stack. The USB console provides the card and diagnostics. No host PHY or
Iron5G core is required for this mode.

### Replay without transmitting

From `integration/iron5g`, run the following on macOS or Linux.

```sh
cargo run --locked --features nrwave/small-blocks --example air_check
python3 qemu.py /path/to/Image --air
```

The example decodes the recorded OCUDU cell and SIB1 and loads the recorded
RRCSetup. It passes variable-size transport blocks from the same UE session
through newmodem's PUSCH encoder and receiver. A simulated peer processes
SRB1 and NAS, establishes AS security and checks the IPv4 assignment.
Downlink signaling enters at the decoded MAC block boundary. This check
does not test live random access, RF timing or ping over a physical bearer.

## Borrowed PHY over USB

This is a second firmware image for the ESP32-S3. It follows the borrowed-radio
flow in [firmware/phone.rs](../../firmware/src/phone.rs). The board runs
[Iron5G](https://github.com/miolini/iron5g)'s `UeModem` with `no_std` and
`alloc`. It uses newmodem's USB driver, SIM card format and IPv4 ping code.
The host runs Iron5G's simulated PHY, gNodeB and 5G core. USB carries MAC
transport blocks and PHY events. The ESP32-S3 RF front end stays off.

The host checks the request byte for byte at the UPF's N6 interface, then
returns an ICMP echo reply through the downlink. The UE checks the source,
destination, ICMP checksum and sequence before reporting success. All traffic
stays in the simulator. Only use the synthetic subscription supplied by the
host. The card travels in plaintext and the simulation repeats its random
access choices.

### Test without a board

Run these commands from `integration/iron5g` on macOS or Linux with stable Rust.

```sh
cargo test --locked
cargo run --locked
```

The local run connects the same USB protocol endpoints through a Unix stream
pair. Each exchange advances one 0.5 ms slot in simulation time, independent
of host or serial port speed. A successful run prints `PASS Iron5G UE`.

## Test in QEMU on Apple Silicon

Install QEMU and supply an uncompressed ARM64 Linux `Image` with initramfs,
PL011 console and Unix sockets built in. The test uses Python 3, cpio and
the Rust toolchain's linker.

```sh
rustup target add aarch64-unknown-linux-musl
python3 qemu.py /path/to/Image
```

The script boots a static copy of the local run as init under QEMU with HVF.
It stops the VM on the success line and fails on timeout or early exit.
This tests the protocol and both endpoints. It does not emulate Xtensa,
physical USB timing or radio hardware.

## Run the USB-only image on an ESP32-S3

Use the [firmware toolchain and board prerequisites](../../README.md#the-firmware).
Build the optional image from the repository root with the ESP environment loaded.

```sh
(cd firmware && cargo build --release --locked --bin iron5g --features iron5g)
```

Back up flash before using the existing flash script. Set `PORT` to the
board's native USB serial device. Flashing replaces the installed image.

```sh
firmware/flash.sh "$PORT" iron5g
cd integration/iron5g
cargo run --locked --release -- board "$PORT"
```

Use the release host for the board's two-second USB response timeout.
The default `newmodem` image continues to use its original UE and radio.

## Wire format

1. The host sends ASCII `I`. The board requests a SIM with `ff 53` and receives
   the existing 51-byte card followed by the UL block size (little-endian u16).
2. Each slot starts with `ff 42`. The board sends uplink items, then the host
   sends downlink items. Each item has a little-endian u16 byte count and an
   Iron5G `RadioItem` including its 12-byte header. Zero ends each direction.
   The receiver rejects frames over 4096 bytes before allocation.
3. The board sends `ff 44` after verifying the echo. A run has a 4096-slot budget.
