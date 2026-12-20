//! Receives signals recorded from a live OCUDU cell.

use nrwave::phy::grid::{Slot, Span, Tuning, RECORDING};
use nrwave::phy::pdcch::{Announcement, Region, Rnti, REGION_BLOCKS};
use nrwave::phy::prach::Occasions;
use nrwave::phy::search::{Cell, Search};
use nrwave::radio::Sample;
use nrwave::stack::access::Turns;
use nrwave::stack::sib1::Sib1;
use nrwave::ue::Receiver;

const SSB_OFFSET: i16 = -10;
const TUNING: Tuning = Tuning::new(2_489_000_000, 0);

fn samples(bytes: &[u8]) -> Vec<Sample> {
    let part = |b: &[u8]| i16::from_le_bytes([b[0], b[1]]);
    bytes.chunks_exact(4).map(|b| Sample::new(part(b), part(&b[2..]))).collect()
}

fn cell() -> Cell {
    let recording = samples(include_bytes!("../bench/esp32s3/cell.iq"));
    Search::new(SSB_OFFSET).in_recording(&recording).expect("the cell is there")
}

/// Slot 1 of frame 32.
fn slot() -> Box<[Sample; RECORDING]> {
    let mut slot = samples(include_bytes!("data/sib1_slot.iq"));
    slot.resize(RECORDING, Sample::ZERO);
    slot.try_into().expect("one slot")
}

#[test]
fn finds_the_cell() {
    let cell = cell();
    assert_eq!((cell.pci.get(), cell.broadcast.frame, cell.ssb_index), (1, 19, 0));
}

#[test]
fn finds_the_announcement() {
    let region = Region::new(&cell(), SSB_OFFSET).unwrap();
    let mut grid = Slot::ZERO;
    grid.load(&slot(), 0..14, TUNING);
    let mut bits = [0; Announcement::BITS];
    let length = region.message_bits();
    assert_eq!(region.find(&grid, 1, Rnti::SYSTEM, &mut bits[..length]), Some(0));
    assert!(Announcement::parse(&bits, REGION_BLOCKS).is_some());
    // Not for anyone else, and not in any other slot.
    assert_eq!(region.find(&grid, 1, Rnti(1), &mut bits[..length]), None);
    assert_eq!(region.find(&grid, 0, Rnti::SYSTEM, &mut bits[..length]), None);
}

#[test]
fn reads_sib1() {
    let region = Region::new(&cell(), SSB_OFFSET).unwrap();
    let mut receiver = Box::new(Receiver::new());
    let message = receiver.in_recording(&slot(), 1, &region, TUNING).expect("SIB1");
    let sib1 = Sib1::parse(message.bytes()).unwrap();
    assert_eq!(sib1.plmn.to_string(), "999-70");
    assert_eq!((sib1.tracking_area, sib1.cell), (Some(1), 411 << 14));

    let access = sib1.access.unwrap();
    assert_eq!(access.occasions, Occasions::new(7, 8, 1, 0).unwrap());
    assert_eq!((access.preambles, access.attempts, access.window, access.contention), (64, 7, 10, 64));
    let span = |start, symbols| Span { start, symbols };
    assert_eq!(access.downlink[..3], [Some(span(2, 12)), Some(span(2, 6)), None]);
    let uplink = access.uplink.iter().flatten().map(|&(s, delay)| (s, delay));
    assert!(uplink.eq([4, 5, 6, 7, 11].map(|delay| (span(0, 14), delay))));
    assert_eq!((access.resources, access.hopping_id, access.advance), (1, None, 100));
    assert_eq!(access.turns, Turns { period: 10, down: 6, symbols: 8 });
}
