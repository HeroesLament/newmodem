use core::fmt::Write;
use core::hint::black_box;
use core::ptr::addr_of_mut;

use nrwave::phy::crc::crc16;
use nrwave::phy::fft::{self, Symbol};
use nrwave::phy::grid::{Slot, Tuning, RECORDING as LENGTH};
use nrwave::phy::ldpc::{self, Decoder, Redundancy};
use nrwave::phy::pbch::{Broadcast, DmrsPosition, Mib, Spacing};
use nrwave::phy::pdcch::{Announcement, Region, Rnti, REGION_BLOCKS};
use nrwave::phy::pdsch::{default_span, Block, BYTES_MAX};
use nrwave::phy::polar::Code;
use nrwave::phy::search::Cell;
use nrwave::phy::Pci;
use nrwave::radio::Sample;
use nrwave::stack::sib1::Sib1;

use super::{parse, report, timed, Usb};

/// A slot of a live OCUDU cell with SIB1 in it.
static RECORDING: [Sample; LENGTH] = {
    let slot: [Sample; LENGTH - 8] = parse(include_bytes!("../../../tests/data/sib1_slot.iq"));
    let (mut out, mut i) = ([Sample::ZERO; LENGTH], 0);
    while i < slot.len() {
        out[i] = slot[i];
        i += 1;
    }
    out
};

const CELL: Cell = Cell {
    pci: Pci::new(1).unwrap(),
    broadcast: Broadcast {
        frame: 32,
        mib: Mib {
            common_spacing: Spacing::Khz15,
            ssb_subcarrier_offset: 8,
            dmrs_position: DmrsPosition::Symbol2,
            sib1_config: 0,
            barred: false,
            reselection_allowed: true,
        },
    },
    ssb_index: 0,
    frame_start: 0,
    frequency_offset_hz: 0,
    quality: 1000,
};

pub fn run(mhz: u32) {
    static mut GRID: Slot = Slot::ZERO;
    static mut DECODER: Decoder = Decoder::new();
    static mut KEPT: ldpc::Kept = ldpc::Kept::new();
    // SAFETY: one thread, and only this function names them.
    let (grid, decoder, kept) =
        unsafe { (&mut *addr_of_mut!(GRID), &mut *addr_of_mut!(DECODER), &mut *addr_of_mut!(KEPT)) };
    let region = Region::new(&CELL, -10).unwrap();
    let tuning = Tuning::new(2_489_000_000, 0);

    let (mut x, mut y) = (Symbol::ZERO, Symbol::ZERO);
    let (_, cycles) = timed(|| fft::channel(black_box(&RECORDING), nrwave::phy::Waveform::NARROW, 3, &mut y, &mut x));
    report("one symbol, FFT and frequency", cycles, mhz);
    let code = Code::new(61, 432).unwrap();
    let (_, cycles) = timed(|| Code::new(black_box(61), black_box(432)));
    report("polar code setup, 61 bits in 432", cycles, mhz);
    let soft: [i8; 432] = core::array::from_fn(|i| if i * 7 % 13 < 6 { 30 } else { -30 });
    let (_, cycles) = timed(|| code.decode(black_box(&soft), black_box(&mut [0; 61])));
    report("polar decode, 61 bits in 432", cycles, mhz);
    let (_, cycles) = timed(|| grid.load(black_box(&RECORDING), 0..2, tuning));
    report("2 symbols to subcarriers", cycles, mhz);
    let mut bits = [0; Announcement::BITS];
    let (element, cycles) = timed(|| region.find(grid, 1, Rnti::SYSTEM, &mut bits));
    report("control channel, message there", cycles, mhz);
    let (_, cycles) = timed(|| region.find(grid, 1, Rnti(1), &mut [0; Announcement::BITS]));
    report("control channel, message for someone else", cycles, mhz);
    let (_, cycles) = timed(|| region.find(grid, 2, Rnti::SYSTEM, &mut [0; Announcement::BITS]));
    report("control channel, nobody there", cycles, mhz);
    let Some(block) = element.and_then(|_| {
        let place = Announcement::parse(&bits, REGION_BLOCKS)?;
        Block::new(place, &region, default_span(place.time, DmrsPosition::Symbol2)?)
    }) else {
        let _ = writeln!(Usb, "no announcement\r");
        return;
    };
    let (_, cycles) = timed(|| grid.load(black_box(&RECORDING), 2..14, tuning));
    report("12 symbols to subcarriers", cycles, mhz);
    let mut message = [0; BYTES_MAX];
    // The hopeless block of the last round.
    kept.clear();
    let (good, cycles) = timed(|| block.receive(grid, 1, &region, Rnti::SYSTEM, decoder, kept, &mut message));
    report("data channel with LDPC", cycles, mhz);
    let (_, cycles) = timed(|| block.receive(grid, 2, &region, Rnti::SYSTEM, decoder, kept, &mut [0; BYTES_MAX]));
    report("data channel, hopeless", cycles, mhz);
    ldpc(decoder, mhz);
    let _ = writeln!(Usb, "checksum good: {}, {} bytes\r", good.is_some(), block.bytes());
    if let Ok(s) = Sib1::parse(&message[..block.bytes()]) {
        let _ = writeln!(Usb, "network {}, area {:?}, gNB {}\r", s.plmn, s.tracking_area, s.cell >> 14);
    }
}

/// The steps of LDPC, with a block like that of SIB1.
fn ldpc(decoder: &mut Decoder, mhz: u32) {
    const SENT: usize = 3_888;
    let mut bytes = [0u8; 94];
    bytes.iter_mut().enumerate().for_each(|(i, b)| *b = (i * 37) as u8);
    let crc = crc16(&bytes[..92]).to_be_bytes();
    bytes[92..].copy_from_slice(&crc);
    let (code, version) = (ldpc::Code::new(752).unwrap(), Redundancy::new(0).unwrap());
    let mut sent = [0; SENT.div_ceil(32)];
    ldpc::encode(code, &bytes, version, SENT, &mut sent, &mut ldpc::Word::new());
    let soft: [i8; SENT] = core::array::from_fn(|i| if sent[i / 32] >> (i % 32) & 1 == 0 { 20 } else { -20 });

    let (_, cycles) = timed(|| decoder.start(black_box(code)));
    report("  LDPC, getting ready", cycles, mhz);
    let (_, cycles) = timed(|| {
        decoder.start(code);
        decoder.add(version, 0, &soft);
    });
    report("  LDPC, getting ready and placing bits", cycles, mhz);
    let mut out = [0; 94];
    decoder.start(code);
    decoder.add(version, 0, &soft);
    let start = super::cycle_count();
    let good = decoder.decode(5, &mut out);
    let cycles = super::cycle_count().wrapping_sub(start);
    report("  LDPC, decoding a clean block", cycles, mhz);
    let _ = writeln!(Usb, "  good: {}\r", good && out == bytes);
}
