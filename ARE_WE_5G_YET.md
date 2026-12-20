# Are we 5G yet?

**Yes, just.** On 2026-12-19 an ESP32-S3 registered with a 5G core and got
pings back with no cable between it and the cell, using nothing but its own
Wi-Fi radio. It is a first light and not a product: one board, one cell, in a
shielded box, at the chip's weakest power step.

On 2026-12-20 it handed over between two cells over the air: it measured both,
reported the better one, and the cell moved it through the core (N2).

| | Simulated radio (ZeroMQ) | On the air |
|---|---|---|
| Find the cell, read MIB and SIB1 | yes | yes |
| Random access and connection | yes | yes |
| Register and get an address | yes | yes |
| Ping | yes | yes |
| Handover | yes | yes |

Tested against one network only: OCUDU (commit 70b847f) with Open5GS. On the
air the cell is a LibreSDR (Zynq-7020 and AD9363) that OCUDU reaches over DIFI,
on band n53 at 2489 MHz, with 30 dB of attenuation, in a grounded foil box.
For handover a second LibreSDR runs a second cell (PCI 2) on the same
frequency, held in time with the first.

The library's way in is `nrwave::phone`: `Phone` finds a cell, `Camped` has read
its settings, `Connected` sends and receives packets.

Last updated: 2026-12-20.

## How to read the tables

Each feature has the strongest proof there is for it:

| Mark | Meaning |
|---|---|
| **Air** | Worked over the air, with the ESP32-S3's own radio, against the live cell |
| **Live** | Worked against a live OCUDU cell over the simulated radio |
| **Test** | Passes tests of its own, never used against a real cell |
| **Part** | Only some of it is there; the notes say what is missing |
| **No** | Not there |

## The kind of cell

| | Supported | Not supported |
|---|---|---|
| Channel | what SIB1 advertises: 5 MHz (25 resource blocks) on the ESP32-S3; 5 and 10 MHz (52) on a PC, Live | wider than 10 MHz, narrower than 5 MHz |
| Subcarriers | 15 kHz | 30, 60, 120 kHz |
| Duplex | TDD, one pattern; on the air one uplink slot in five | FDD, two patterns |
| Antennas | 1 | MIMO, beams |
| Modulation | QPSK | 16QAM and up |
| Block size | one code block: up to 2,400 bits on the ESP32-S3, 3,840 on a PC | more code blocks, LDPC base graph 1 |
| Bandwidth parts | the first one, the whole carrier | any other, or one that starts above the carrier's edge |
| Carriers | 1 | carrier aggregation, dual connectivity |

The test cell is band n53 at 2489 MHz.

## Physical layer, from the cell

| Feature | Status | Module | Notes |
|---|---|---|---|
| Primary and secondary synchronisation | Air | `phy::search`, `phy::ssb` | up to 5 kHz off frequency |
| Frequency and time from several blocks | Air | `phy::search` | middle of 12 |
| Finding the crystal's error | Air | `phone` | looks up to 24 kHz to either side, then tunes the radio |
| Frequency and time tracking | Air | `phy::track` | from every data block that could be read |
| Staying on a cell without a connection | Air | `phone` | follows it and reads SIB1 again; no paging |
| Broadcast channel (PBCH, MIB) | Air | `phy::pbch` | blocks are not added up |
| Control channel (PDCCH) | Air | `phy::pdcch` | common region; formats 0_0 and 1_0 |
| ...own region | Part | `phy::pdcch` | from the lowest block, 2 symbols, levels 4 and 8; Air at 24 blocks, Live at 48 |
| ...formats 0_1, 1_1, 2_x | No | | |
| Data channel (PDSCH) | Air | `phy::pdsch` | mapping type A, allocation type 1 |
| Repeats added up (HARQ) | Air | `phy::ldpc` | 2 blocks at a time |
| Interference weighed out | Air | `phy::pdsch` | data channel only |
| Polar codes | Air | `phy::polar` | successive cancellation, no list |
| LDPC | Air | `phy::ldpc` | base graph 2 |
| CSI-RS, tracking reference signal | No | | |
| Measuring other cells | Air | `ue::session` | SS-RSRP from the SSS, referenced to the PSS; the neighbour is found among all 1007 cells, a part each 40 ms; layer 3 filter |

## Physical layer, to the cell

| Feature | Status | Module | Notes |
|---|---|---|---|
| Preamble (PRACH) | Air | `phy::prach` | long format 0, one occasion in a frame |
| ...short formats | No | | |
| Data channel (PUSCH) | Air | `phy::pusch` | CP-OFDM |
| ...with answers inside | Air | `phy::pusch` | up to 2 bits |
| ...DFT-s-OFDM | No | | lower peaks, worth having for a small amplifier |
| Control channel (PUCCH) | Part | `phy::pucch` | Air, format 0 only |
| ...formats 1 to 4 | No | | |
| Permission request (SR) | Air | `ue::session` | |
| Sounding signal (SRS) | No | | |
| Timing advance | Part | `ue::session` | the first one is Air; later commands only tested |
| Power control | No | | one fixed power step, each burst at full scale of the converter |
| Channel reports (CSI) | No | | |

## Protocols

| Feature | Status | Module | Notes |
|---|---|---|---|
| MAC: random access, 4 steps | Air | `ue` | the cell asking for message 3 again is not supported |
| MAC: buffer status | Air | `stack::mac` | short form |
| MAC: power headroom, DRX | No | | |
| RLC: acknowledged mode | Air | `stack::rlc` | 4 messages at a time; keeps nothing that arrives out of order |
| RLC: reports with what is missing | Part | `stack::rlc` | both ways; the parsing of pieces is only tested |
| RLC: unacknowledged mode | No | | voice and the like |
| PDCP: numbering, signatures | Air | `stack::pdcp` | NIA2 (AES) |
| PDCP: encryption | Test | `stack::pdcp` | NEA2 (AES); the test cell picks none |
| SDAP | Part | `ue::session` | header read and written, one flow |
| RRC: setup, security, reconfiguration | Air | `stack::rrc` | release 15 messages |
| RRC: release | Part | `ue::session` | noticed, then it is over |
| RRC: reestablishment, inactive, SRB2 | No | | |
| RRC: measurement reports | Air | `stack::rrc` | event A3 only; OCUDU starts the handover from them |
| RRC: handover | Air | `stack::rrc`, `phone` | reconfiguration with sync, new keys, random access on the target; the target is taken to be set up like the source; no T304 or reestablishment |
| Paging | No | | |
| NAS: registration | Air | `stack::nas` | no deregistration, no update |
| NAS: 5G-AKA with MILENAGE | Air | `stack::nas`, `crypto` | |
| ...replayed challenges refused | No | | **security gap**: the sequence number is not checked |
| NAS: hidden identity (SUCI) | No | | **privacy gap**: the subscriber number goes out in the clear |
| NAS: data session, IPv4 | Air | `stack::nas` | one session, network `internet` |
| IPv6, slices, several sessions | No | | |
| SNOW 3G and ZUC (NEA/NIA 1 and 3) | No | | AES only |

## On the ESP32-S3

| Feature | Status | Notes |
|---|---|---|
| Own receive driver, 16 MS/s | Air | `firmware`; needs Espressif's radio library |
| 16 to 7.68 MS/s conversion | Air | assembly, 8 taps; with everything around it 0.88 ms for 1 ms of signal |
| Hot loops in assembly | Air | checked against plain Rust on the chip |
| Phone with samples over USB | Live | registers and pings. In real time 1 burst would have been late, by 0.17 ms, with a cell that gives 6 slots to answer (needs a patched OCUDU); more with the usual 4 |
| Phone on its own radio: find the cell, read SIB1 | Air | 0.7 to 1.6 s from nothing |
| Phone on its own radio: register and ping | Air | online 0.45 to 0.65 s after the cell was read; see "How sturdy" |
| Recording without gaps | Air | one core does only that; 2,000 slots in a row in real time, none lost, SIB1 in 100 of 100 places |
| Second core | Air | runs the phone |
| Program in external memory | Air | copied there at the start, as the flash is too slow next to the recordings |
| Transmit driver, 40 MS/s | Air | the Wi-Fi hardware's test engine plays samples from memory; a burst leaves within a processor cycle of its time |
| 7.68 to 40 MS/s conversion | Air | assembly, 6 taps, copies 48 dB down; 6.9 cycles a sample |
| Bursts sent while they are still being made | Air | a data burst takes 2 ms to make and the cell gives 4 ms from asking to sending |
| Switching between sending and receiving in time | Air | one register, about 1 us; the receiver stops listening 0.6 to 1.2 ms before a burst, as both ways share memory |

## Cells on LibreSDR

| Feature | Status | Notes |
|---|---|---|
| Repeat a recording | Air | `lab/scripts/play.exs` |
| Compare crystals | Air | `lab/scripts/measure.sh`, with an older firmware; the boards are up to 2 ppm apart |
| Live OCUDU cell through LibreFronthaul | Air | timed transmit and receive in the FPGA; DIFI to OCUDU, 3 ms ahead |
| Frequency correction for each radio | Air | the FPGA sets the crystal's tuning voltage; a third board listens to both cells and steers the second, within about 2 us |
| Second cell | Air | PCI 2, same frequency, 5 ms behind the first |

## How sturdy

OCUDU over the simulated radio, with recorded Wi-Fi of the neighbourhood laid
over everything the phone hears. At 0 dB the cell is as strong as the quiet
moments of that recording; the Wi-Fi packets are 10 to 20 dB stronger.

| Cell level | Read SIB1 | Of those, got an address | Pings back | Middle time |
|---|---|---|---|---|
| 30 dB | 5 of 5 | 5 | 25 of 25 | 47 ms |
| 0 dB | 28 of 30 | 28 | 140 of 140 | 150 ms |

Both with control channel level 8 and the most robust data rates set at the
cell. With OCUDU's usual settings it does worse. Each try is one call, with up to
seven preambles; the program then gives up, where a finished phone would start
again. With 6 slots to answer, which the ESP32-S3 likes better, the second row gets worse: 20 online of
27 that read SIB1.

On the air, against the live cell, one call each and no second try:

| Firmware and cell | Registered and pinged | Pings back | Ping time |
|---|---|---|---|
| First that worked, 3 uplink slots in 10 | 5 of 6 | 25 of 25 | 200 to 600 ms |
| 1 uplink slot in 5 | 7 of 8 | 35 of 35 | 30 to 230 ms, mostly 40 to 110 |
| Latest, same cell | 10 of 10 | 50 of 50 | 39 to 349 ms, middle 111 |

The one that failed in the second row was turned away by the cell, which was full
of connections that earlier runs had left without a word.

What makes it fragile:

- The phone needs 2 ms to make a data burst, so it cannot send in two slots in
  a row. The cell is set up with one uplink slot in five.
- OCUDU waits 10 ms at most for its answer to a preamble to be due. The link to
  the radio had to be shortened to 3 ms for that.
- Power is whatever the weakest step gives, at one distance.

## What is left

1. Leaving properly. The firmware calls again by itself, up to four times,
   but that has not been needed in a run yet.
2. Power control, and more than one distance.
3. Handover that holds: with a weaker uplink to the target cell the phone is
   dropped there, and the first cell is chosen by what the search finds, not
   by strength.
4. The two gaps marked under NAS.

## Keeping this honest

- A feature moves up only with a run to show for it. "It should work" is
  **Test** at best.
- **Live** and **Air** mean it worked in the setup above. Other base stations
  may do things differently.
- Nothing here has been through conformance tests (TS 38.521, TS 38.523).
