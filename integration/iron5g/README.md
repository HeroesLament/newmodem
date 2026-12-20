# Iron5G UE over USB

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

## Test without a board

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

## Run on an ESP32-S3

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
