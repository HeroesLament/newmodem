# The lab

The author's test setups for newmodem. They need more than a PC and a board,
and are here as examples; nothing outside this directory depends on them.

```sh
cargo build --release -p newmodem-lab     # newmodem-lab, air, nrwatch, refcheck
```

## Programs

| Program | What it does |
|---|---|
| `newmodem-lab` | Test setups over the simulated radio: two base stations and a handover forced through OCUDU's remote control, interference laid over the cell, the PC's simulated radio lent to a board |
| `air` | The board over USB: recordings, cell search and SIB1 with its own radio, crystal offsets from recordings |
| `nrwatch` | A web page with how the base stations hear the phone, from OCUDU's metrics; can ask a gNB to hand the phone over |
| `refcheck` | Frame timing and carrier of the cells in a recording from a LibreFronthaul board |

Each one prints its usage when run without arguments.

## Scripts

For LibreSDR boards (Zynq-7020 and AD9363) running nervezynq, reached as
`nerves@ADDRESS`, with the scripts in `/data/newmodem` on the board.

| Script | What it does |
|---|---|
| `scripts/play.exs` | Repeats a recorded piece of the cell from a board |
| `scripts/hear.exs` | Records pieces of the cell on a board, receive only |
| `scripts/camp.sh` | A board repeats the cell while the ESP32-S3 finds it and reads SIB1, again and again |
| `scripts/measure.sh` | A board repeats the cell while the ESP32-S3 and other boards follow it; compares their crystals |

These transmit. Read [Before you transmit](../README.md#before-you-transmit)
first.
