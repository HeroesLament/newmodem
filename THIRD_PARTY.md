# Third-party material

nrwave and newmodem are licensed MIT OR Apache-2.0 (see `LICENSE-MIT` and
`LICENSE-APACHE`). The items below come from elsewhere, or were informed by
other projects, and keep their own terms.

## Iron5G (MIT)

The optional on-air and USB integrations link the `sw-nr` and `sw-ntn-geo` crates from
[Iron5G](https://github.com/miolini/iron5g/tree/189993c7741809320684bfa440250d1ea71d62f8).
Copyright (c) 2026 Artem Andreenko. See [the MIT license](LICENSES/Iron5G-MIT.txt).

## Tables transcribed from OCUDU (BSD-3-Clause-Open-MPI)

The values are 3GPP's. They were transcribed from OCUDU's copy of the tables:

| File | Table |
|---|---|
| `src/phy/polar_tables.rs` | TS 38.212 table 5.3.1.2-1 (polar reliability sequence), sub-block interleaver, interleaver pattern |
| `src/phy/prach_tables.rs` | TS 38.211 table 6.3.3.1-3 (PRACH root sequences) |
| `src/phy/pucch.rs`, `BASE` | TS 38.211 table 5.2.2.2-2 (low-PAPR base sequence phases) |

OCUDU: <https://gitlab.com/ocudu/ocudu>, Copyright (C) 2021-2026 Software
Radio Systems Limited, Copyright (C) 2026 OCUDU contributors. License text:
`LICENSES/OCUDU-BSD-3-Clause-Open-MPI.txt`.

No OCUDU code is included. Test vectors in `tests/data/` and `bench/` are
recordings and messages of OCUDU cells run by the author.

## ESP-IDF second-stage bootloader (Apache-2.0)

`firmware/esp32s3-bootloader.bin` is Espressif's ESP-IDF 2nd stage bootloader
for the ESP32-S3, ESP-IDF version string `v6.1-829-g9a97f6c54ec`. ESP-IDF:
<https://github.com/espressif/esp-idf>, Copyright Espressif Systems (Shanghai)
Co., Ltd., Apache License 2.0 (`LICENSE-APACHE`).

`firmware/partitions.bin` is a partition table for that bootloader.

## Espressif radio library

The firmware links Espressif's binary radio (PHY) library through the
`esp-phy` crate. It is fetched by Cargo and not stored in this repository.
Its terms are those of the crate and of Espressif.

## ESP32-S3 sample engine: NoModem / esp-sdr

How the ESP32-S3's Wi-Fi hardware records and plays raw samples is not
documented by Espressif. The register addresses, bit positions and ROM entry
points in `firmware/src/radio.rs` were learnt from the `esp_sdr` component of
NoModem (<https://github.com/jonathanmuller/NoModem>, AGPL-3.0) and from
esp-sdr (<https://github.com/ESPARGOS/esp-sdr>, GPL-3.0). These are facts about
the hardware, used for interoperability. No code, comments or structure of
either project is included; the driver is written from scratch.

## 3GPP specifications

Constants, tables and the message grammar in `src/stack/schema_tables.rs`
follow 3GPP TS 38.211, 38.212, 38.213, 38.214, 38.321, 38.322, 38.323, 38.331,
24.501, 33.501 and 35.206 / 35.208.
