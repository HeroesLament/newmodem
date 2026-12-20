//! What the uplink sends must not change unnoticed. The test program for the
//! ESP32-S3 (`bench/esp32s3/src/uplink.rs`) checks for the same numbers.

use nrwave::phy::crc::crc16;
use nrwave::phy::grid::{Span, Tuning, RECORDING};
use nrwave::phy::ldpc::Redundancy;
use nrwave::phy::pbch::DmrsPosition;
use nrwave::phy::pdcch::Rnti;
use nrwave::phy::prach::{Occasions, PREAMBLE};
use nrwave::phy::pucch::{Place, Report};
use nrwave::phy::pusch::{Acks, Encoder, Grant, Sender};
use nrwave::phy::uplink::Modulator;
use nrwave::phy::{Aligned, Pci};
use nrwave::radio::Sample;

const GOOD: Report<'static> = Report { answers: &[true], request: false };

/// Over the samples of a slot at 7.68 MS/s and the few after it that a
/// recording holds, whatever the largest slot the build has room for.
fn checksum(burst: &[Sample]) -> u16 {
    burst[..7_680 + 8].iter().fold(0, |c, s| {
        let ([a, b], [d, e], [f, g]) = (c.to_le_bytes(), s.re.to_le_bytes(), s.im.to_le_bytes());
        crc16(&[a, b, d, e, f, g])
    })
}

/// The kind of burst OCUDU has heard: a preamble, a request in blocks 5 to 7,
/// and an answer in the first resource.
#[test]
fn sends_what_it_always_sent() {
    let tuning = Tuning::new(2_489_000_000, 0);
    let pci = Pci::new(1).unwrap();
    let mut burst = Box::new(Aligned([Sample::ZERO; RECORDING]));
    let burst = &mut burst.0;
    Occasions::new(7, 8, 1, 0).unwrap().write(42, &mut burst[..PREAMBLE]);
    let preamble = checksum(burst);

    burst.fill(Sample::ZERO);
    let span = Span { start: 0, symbols: 14 };
    let grant = Grant { first_block: 5, blocks: 3, span, rate: 0, version: Redundancy::FIRST };
    let message = [52, 0x12, 0x46, 0x8a, 0xcf, 0x13, 0x46, 63];
    let mut encoder = Box::new(Encoder::new());
    let mut modulator = Modulator::new(burst, tuning);
    assert!(encoder.write(
        &message,
        &grant,
        8,
        &Sender { rnti: Rnti(0x4601), pci, dmrs_position: DmrsPosition::Symbol2 },
        Acks::NONE,
        &mut modulator
    ));
    let request = checksum(burst);

    burst.fill(Sample::ZERO);
    Place::common(1, 0, pci, None, 25).unwrap().write(7, GOOD, &mut Modulator::new(burst, tuning));
    assert_eq!([preamble, request, checksum(burst)], [0x3fc5, 0x510f, 0xa8e9]);
}
