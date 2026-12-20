# nrwave

5G NR for a small phone (UE), in Rust. `no_std`, no heap, no floating point at
run time, no dependencies. Runs on a PC and on an ESP32-S3.

**What works and what does not: [Are we 5G yet?](ARE_WE_5G_YET.md)** In short:
it registers and pings against an OCUDU cell, in simulation and, on an ESP32-S3
with its own radio, over the air, and hands over between two cells on the
cell's order, from its own measurement reports.

## newmodem and NoModem

[NoModem](https://github.com/jonathanmuller/NoModem) showed that the
ESP32-S3's Wi-Fi radio can record and play raw samples, and used it as an LTE
phone. newmodem takes the same idea to 5G NR. It is a separate implementation
in Rust and shares no code with NoModem (AGPL-3.0) or esp-sdr (GPL-3.0); only
facts about the hardware were learnt from them. See
[THIRD_PARTY.md](THIRD_PARTY.md).

## What is in it

| Module | What it is |
|---|---|
| `phone` | The way in: from switching on to sending packets |
| `ue` | What to receive and send when |
| `stack` | MAC, RLC, PDCP, RRC, NAS |
| `phy` | Waveforms and codes, each usable alone |
| `crypto` | AES, SHA-256, MILENAGE |
| `radio` | What a radio has to do to be used here |
| `remote` | A radio at the other end of a serial line |
| `zmq` | A simulated radio that speaks to OCUDU (feature `zmq`) |

The phone built on it is called **newmodem**: a program for a PC and firmware
for the ESP32-S3.

## Layout

| Directory | What it is |
|---|---|
| `src/` | The library, `nrwave`, and the PC program `newmodem` (`src/bin`) |
| `firmware/` | newmodem for the ESP32-S3; a crate of its own, as it builds with Espressif's toolchain |
| `xtask/` | `cargo xtask`: builds, flashes and watches the firmware |
| `bench/` | Times the library on the ESP32-S3 |
| `tests/` | Tests against recordings of a live cell |
| `lab/` | The author's test setups; nothing else depends on it |

## Using it

Supply a radio by implementing `radio::Radio`: it records and sends bursts at
given times, at 7.68 MS/s, and at the higher rates of wider channels if it can
(`set_sample_rate_hz`). The phone looks for the cell in the narrow channel and
follows the width SIB1 gives. Then each step gives the type for the next one:

```rust
let mut memory = Box::new(Memory::new());
let carrier = Carrier { centre_hz: 2_489_000_000, ssb_offset: -10 };
let mut phone = Phone::new(radio, &mut memory, carrier);

let camped = phone.camp()?;                        // finds the cell, reads SIB1
let mut connected = camped.connect(sim, identity)?; // calls it
loop {
    connected.slot(&mut |event| { /* address, packets, release */ })?;
    if connected.address().is_some() {
        connected.send(&packet);
    }
}
```

`Memory` is about 180 KB and belongs in a `static` on a microcontroller.

## Quick start

On a PC, against an OCUDU or srsRAN gNB on the ZeroMQ radio:

```sh
cargo newmodem ping --arfcn 497800 --ssb-arfcn 497770 --sim my.sim
```

The two channel numbers are the `dl_arfcn` and `dl_ssb_arfcn` that the gNB
prints when it starts. `my.sim` holds the SIM card: identity (IMSI), key and
OPc, separated by spaces, as the core knows it. The gNB is looked for at
`localhost:4556` (`--gnb`), its sample rate is found by itself, and the phone
pings `10.45.0.1` (`--to`). `cargo newmodem help` lists the rest.

On an ESP32-S3 board, with the [Espressif Rust toolchain](https://docs.espressif.com/projects/rust/book/)
(`espup install`) and `cargo install espflash`:

```sh
cp my.sim newmodem.sim     # git ignores it; built into the firmware
cargo xtask doctor         # checks the tools, the SIM card and the board
cargo xtask run --arfcn 497800 --ssb-arfcn 497770
                           # builds, flashes, and shows what the board says
```

`cargo xtask help` lists the rest (`build`, `flash`, `monitor`, `ports`).
The board transmits: read [Before you transmit](#before-you-transmit) first.

## The firmware

`firmware/` is newmodem for an ESP32-S3 board with 16 MB of flash and PSRAM.
It was developed on a Waveshare ESP32-S3 industrial controller; any ESP32-S3
with an antenna on its Wi-Fi port should do. The Espressif Rust
toolchain (`espup`) is needed.

The SIM card is built in, from `newmodem.sim` (or `--sim FILE`, or
`NEWMODEM_SIM`): the identity (IMSI), the key and the OPc, separated by spaces,
key and OPc in hex. Without it the board waits for orders over USB
(`newmodem board`). `cargo xtask flash` writes the ESP-IDF bootloader and
partition table in `firmware/` with the program. Back up the board's flash
first (`espflash read-flash`).

The cell it expects: 5 MHz, 15 kHz subcarriers, TDD with one uplink slot in
five; tested on band n53. [Are we 5G yet?](ARE_WE_5G_YET.md) lists what is
and is not supported.

## The lab

[`lab/`](lab/README.md) holds the author's test setups, which need more than a
PC and a board: two OCUDU cells and a handover, LibreSDR boards as cells,
recordings. Nothing outside it depends on it.

## Before you transmit

This is an experiment. Sending on a band takes a licence or a shielded room.

## License

[MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option.

Third-party material and what was learnt from other projects:
[THIRD_PARTY.md](THIRD_PARTY.md). In short: three 3GPP tables were transcribed
from OCUDU (BSD-3-Clause-Open-MPI, `LICENSES/`), the firmware ships Espressif's
ESP-IDF bootloader (Apache-2.0), and the ESP32-S3 sample engine's registers
were learnt from NoModem's `esp_sdr`, with no code taken.
