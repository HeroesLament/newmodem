//! What it takes to send: preamble, first message, answer.

use core::fmt::Write;
use core::hint::black_box;

use nrwave::phy::crc::crc16;
use nrwave::phy::grid::{Span, Tuning, RECORDING};
use nrwave::phy::ldpc::{self, Redundancy};
use nrwave::phy::pbch::DmrsPosition;
use nrwave::phy::pdcch::Rnti;
use nrwave::phy::prach::{Occasions, PREAMBLE};
use nrwave::phy::pucch::{Place, Report};
use nrwave::phy::pusch::{Acks, Encoder, Grant, Sender};
use nrwave::phy::uplink::Modulator;
use nrwave::phy::{Aligned, Pci};
use nrwave::radio::Sample;

use super::{report, timed, Usb};

/// Checksums of what a PC makes of the same.
const EXPECTED: [u16; 3] = [0x3fc5, 0x510f, 0xa8e9];

pub fn run(mhz: u32) {
    // On the stack (52 KB), as there is no room for them next to the memory of
    // the receiver.
    let mut burst = Aligned([Sample::ZERO; RECORDING]);
    let burst = &mut burst.0;
    let mut encoder = Encoder::new();
    let tuning = Tuning::new(2_489_000_000, 0);
    let pci = Pci::new(1).unwrap();

    burst.fill(Sample::ZERO);
    let occasions = Occasions::new(7, 8, 1, 0).unwrap();
    let (_, cycles) = timed(|| occasions.write(black_box(42), &mut burst[..PREAMBLE]));
    report("preamble", cycles, mhz);
    let preamble = checksum(burst);

    burst.fill(Sample::ZERO);
    let span = Span { start: 0, symbols: 14 };
    let grant = Grant { first_block: 5, blocks: 3, span, rate: 0, version: Redundancy::FIRST };
    let message = [52, 0x12, 0x46, 0x8a, 0xcf, 0x13, 0x46, 63];
    let (_, cycles) = timed(|| {
        let mut modulator = Modulator::new(burst, tuning);
        encoder.write(
            black_box(&message),
            &grant,
            8,
            &Sender { rnti: Rnti(0x4601), pci, dmrs_position: DmrsPosition::Symbol2 },
            Acks::NONE,
            &mut modulator,
        )
    });
    report("request, 11 bytes in 3 blocks", cycles, mhz);
    let request = checksum(burst);

    burst.fill(Sample::ZERO);
    let answer = Place::common(1, 0, pci, None, 25).unwrap();
    let (_, cycles) = timed(|| answer.write(black_box(7), GOOD, &mut Modulator::new(burst, tuning)));
    report("answer to a block", cycles, mhz);
    let answered = checksum(burst);
    let grant = Grant { first_block: 0, blocks: 25, span, rate: 4, version: Redundancy::FIRST };
    let sender = Sender { rnti: Rnti(0x4601), pci, dmrs_position: DmrsPosition::Symbol2 };
    let acks = Acks { answers: &[true], weight: 11 };
    let (_, cycles) = timed(|| {
        let mut modulator = Modulator::new(burst, tuning);
        encoder.write(black_box(&[0x5a; 253]), &grant, 8, &sender, acks, &mut modulator)
    });
    report("full block, 253 bytes in 25 blocks", cycles, mhz);
    {
        // When each of its symbols is done, counted from the start.
        let times = [const { core::cell::Cell::new(0u32) }; 15];
        let n = core::cell::Cell::new(1);
        let tell = |_| {
            times[n.get().min(14)].set(crate::cycle_count());
            n.set(n.get() + 1);
        };
        times[0].set(crate::cycle_count());
        let mut modulator = Modulator::new(burst, tuning).telling(&tell);
        let _ = encoder.write(black_box(&[0x5a; 253]), &grant, 8, &sender, acks, &mut modulator);
        let d: [u32; 14] = core::array::from_fn(|i| times[i + 1].get().wrapping_sub(times[i].get()));
        let _ = writeln!(Usb, "  its symbols, the first with the code: {d:?}\r");
    }
    let code = ldpc::Code::new(253 * 8 + 16).unwrap();
    static mut WORD: ldpc::Word = ldpc::Word::new();
    // SAFETY: as there is one thread.
    let word = unsafe { &mut *core::ptr::addr_of_mut!(WORD) };
    let bits = [0x5au8; 255];
    let mut sent = [0u32; 208];
    let (_, cycles) = timed(|| ldpc::encode(code, black_box(&bits), Redundancy::FIRST, 6600, &mut sent, word));
    report("  its code", cycles, mhz);
    let (_, cycles) = timed(|| ldpc::encode(code, black_box(&bits), Redundancy::FIRST, 0, &mut sent, word));
    report("  its code, nothing sent", cycles, mhz);
    let mut row = nrwave::phy::grid::Row::ZERO;
    row.0.fill(Sample::new(8192, -8192));
    let (_, cycles) = timed(|| Modulator::new(burst, tuning).symbol(black_box(&row), 3));
    report("  one symbol", cycles, mhz);
    {
        let mut modulator = Modulator::new(burst, tuning);
        modulator.symbol(&row, 3);
        let t = modulator.symbol_timed(black_box(&row), 3, &crate::cycle_count);
        let d: [u32; 6] = core::array::from_fn(|i| t[i + 1].wrapping_sub(t[i]));
        let _ = writeln!(Usb, "    of it: copy in, swap, transform, turn, swap, copy out: {d:?}\r");
        let (_, cycles) = timed(|| {
            black_box(&mut Modulator::new(burst, tuning));
        });
        report("    a new modulator", cycles, mhz);
    }
    let aes = nrwave::crypto::aes::Aes::new(&[7; 16]);
    let (_, cycles) = timed(|| nrwave::crypto::aes::Aes::new(black_box(&[7; 16])));
    report("AES key", cycles, mhz);
    let (_, cycles) = timed(|| aes.encrypt(black_box(&[7; 16])));
    report("AES block", cycles, mhz);
    let (_, cycles) = timed(|| nrwave::crypto::sha256::derive(black_box(&[7; 32]), 1, [&[1; 32]]));
    report("key from a key", cycles, mhz);
    let (_, cycles) = timed(|| black_box(&mut *burst).fill(Sample::ZERO));
    report("silence for a slot, one sample at a time", cycles, mhz);
    let (_, cycles) = timed(|| nrwave::phy::silence(black_box(&mut *burst)));
    report("silence for a slot", cycles, mhz);
    let same = [preamble, request, answered];
    let _ = writeln!(Usb, "  uplink same as on a PC: {} {same:04x?}\r", same == EXPECTED);
}

const GOOD: Report<'static> = Report { answers: &[true], request: false };

fn checksum(burst: &[Sample]) -> u16 {
    burst.iter().fold(0, |c, s| {
        let ([a, b], [d, e], [f, g]) = (c.to_le_bytes(), s.re.to_le_bytes(), s.im.to_le_bytes());
        crc16(&[a, b, d, e, f, g])
    })
}
