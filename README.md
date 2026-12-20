# nrwave

5G NR for a small phone (UE), in Rust. `no_std`, no heap, no floating point at
run time, no dependencies. Runs on a PC and on an ESP32-S3.

**What works and what does not: [Are we 5G yet?](ARE_WE_5G_YET.md)** In short:
it registers and pings against an OCUDU cell, in simulation and, on an ESP32-S3
with its own radio, over the air.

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

The phone built on it is called **newmodem**: a program for a PC in `src/bin`,
and firmware for the ESP32-S3 in `firmware/`. `bench/` times the library there.

## Using it

Supply a radio by implementing `radio::Radio`: it records and sends bursts at
given times, at 7.68 MS/s. Then each step gives the type for the next one:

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

## Building

```sh
cargo test --features zmq                                # on a PC
cargo run --release --features zmq --bin newmodem        # shows its usage
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  -Zbuild-std=core --features esp32s3                    # for the ESP32-S3
```

## Before you transmit

This is an experiment. Sending on a band takes a licence or a shielded room.

## License

[MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option.

How the ESP32-S3's Wi-Fi hardware records and plays plain samples is not
documented by Espressif. Where the registers are, and what they do, was learnt
from the `esp_sdr` component of [NoModem](https://github.com/jonathanmuller/NoModem);
no code of it is in here.

The constants are those of the 3GPP specifications. Those for the polar codes,
the preambles and the PUCCH were taken from OCUDU's copy of them
(BSD-3-Clause-Open-MPI).
