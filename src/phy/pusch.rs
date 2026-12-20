//! Uplink data channel: TS 38.211 section 6.3.1 and TS 38.214 section 6.1.

use super::crc::crc16;
use super::gold::Gold;
use super::grid::{signs, start_and_length, Row, Span};
use super::kernel;
use super::ldpc::{self, Code, Redundancy, Word, K_MAX};
use super::pbch::DmrsPosition;
use super::pdcch::Rnti;
use super::pdsch::{block_size, pilot_symbols, RATES};
use super::uplink::{Modulator, AMPLITUDE};
use super::waveform::MAX_BLOCKS;
use super::Pci;
use crate::radio::Sample;

/// Most bits a slot can hold.
const SENT_MAX: usize = 2 * 12 * MAX_BLOCKS * 13;

/// Permission to send a data block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Grant {
    /// First resource block of the channel.
    pub first_block: usize,
    /// Number of resource blocks.
    pub blocks: usize,
    /// Symbols to send in.
    pub span: Span,
    /// Row of the table of rates.
    pub rate: u8,
    /// Redundancy version.
    pub version: Redundancy,
}

impl Grant {
    /// Reads the resource blocks from their one `number`, among the `channel`
    /// blocks of the uplink.
    pub fn new(number: usize, channel: usize, span: Span, rate: u8, version: Redundancy) -> Option<Self> {
        let (first_block, blocks) = start_and_length(number, channel)?;
        let grant = Self { first_block, blocks, span, rate, version };
        grant.size().map(|_| grant)
    }

    /// Bits of the message, or `None` for more than QPSK.
    fn size(&self) -> Option<usize> {
        let rate = *RATES.get(self.rate as usize)? as usize;
        // Which symbol comes first does not change their number.
        let pilots = pilot_symbols(self.span, DmrsPosition::Symbol2).count();
        block_size(self.blocks, self.span.symbols - pilots, rate)
    }

    /// Bytes of the message.
    pub fn bytes(&self) -> usize {
        self.size().unwrap_or(0) / 8
    }
}

/// Who sends.
#[derive(Clone, Copy, Debug)]
pub struct Sender {
    /// Address of the phone.
    pub rnti: Rnti,
    /// Identity of the cell.
    pub pci: Pci,
    /// First reference symbol.
    pub dmrs_position: DmrsPosition,
}

/// Answers to downlink blocks that travel inside an uplink block.
#[derive(Clone, Copy, Debug)]
pub struct Acks<'a> {
    /// Whether each block was good, at most two.
    pub answers: &'a [bool],
    /// Row of the table of weights against data.
    pub weight: u8,
}

impl Acks<'_> {
    /// No answers.
    pub const NONE: Acks<'static> = Acks { answers: &[], weight: 0 };

    /// Bits for `count` answers among `all` subcarriers with data, of which
    /// `after` come after the first reference symbol (TS 38.212, section
    /// 6.3.2.4.1.1). `k` is the size of the code block.
    fn bits(&self, count: usize, all: usize, after: usize, k: usize) -> usize {
        let weight = WEIGHTS[self.weight as usize % WEIGHTS.len()] as usize;
        2 * (count * all * weight).div_ceil(1000 * k).min(after)
    }
}

/// TS 38.213, table 9.3-1, times 1000.
const WEIGHTS: [u16; 16] =
    [1000, 2000, 2500, 3125, 4000, 5000, 6250, 8000, 10000, 12625, 15875, 20000, 31000, 50000, 65535, 65535];

/// Picks `bits / 2` subcarriers out of `places`, evenly: every so many, and
/// how many.
fn spread(bits: usize, places: usize) -> (usize, usize) {
    if bits >= 2 * places {
        (1, places)
    } else {
        (2 * places / bits.max(1), bits.div_ceil(2))
    }
}

/// Memory to prepare a block in (5 KB).
pub struct Encoder {
    word: Word,
    sent: [u32; SENT_MAX / 32 + 2],
}

impl Encoder {
    /// Memory with nothing in it.
    pub const fn new() -> Self {
        Self { word: Word::new(), sent: [0; SENT_MAX / 32 + 2] }
    }

    /// Writes `message` into a burst for slot `number` of a frame, as granted.
    /// What is left of the block is filled with zeros. False if the message is
    /// too long.
    #[must_use]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), allow(unsafe_code))]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), link_section = ".rwtext.hot")]
    #[cfg_attr(all(feature = "esp32s3", target_arch = "xtensa"), inline(never))]
    pub fn write(
        &mut self,
        message: &[u8],
        grant: &Grant,
        number: usize,
        sender: &Sender,
        acks: Acks<'_>,
        modulator: &mut Modulator<'_>,
    ) -> bool {
        let &Sender { rnti, pci, dmrs_position } = sender;
        let bytes = grant.bytes();
        let Some(code) = Code::new(8 * bytes + 16) else { return false };
        if message.len() > bytes {
            return false;
        }
        let mut block = [0u8; K_MAX / 8];
        block[..message.len()].copy_from_slice(message);
        let checksum = crc16(&block[..bytes]).to_be_bytes();
        block[bytes..bytes + 2].copy_from_slice(&checksum);

        let pilots = pilot_symbols(grant.span, dmrs_position);
        let is_pilot = |l: usize| pilots.clone().any(|p| p == l);
        let symbols = grant.span.start..grant.span.start + grant.span.symbols;
        let per_symbol = 12 * grant.blocks;
        let half = symbols.clone().filter(|&l| !is_pilot(l)).count() * per_symbol;
        ldpc::encode(code, &block[..bytes + 2], grant.version, 2 * half, &mut self.sent, &mut self.word);
        // Sixteen bits from `at` on, with a gap after each.
        let sixteen = |at: usize| {
            let two = self.sent[at / 32] as u64 | (self.sent[at / 32 + 1] as u64) << 32;
            let x = (two >> (at % 32)) as u32 & 0xffff;
            let x = (x | x << 8) & 0x00ff_00ff;
            let x = (x | x << 4) & 0x0f0f_0f0f;
            let x = (x | x << 2) & 0x3333_3333;
            (x | x << 1) & 0x5555_5555
        };
        // Eight bits from `at` on.
        let sent = |at: usize| {
            let two = self.sent[at / 32] as u64 | (self.sent[at / 32 + 1] as u64) << 32;
            (two >> (at % 32)) as u8
        };

        // Answers replace data on a few subcarriers, which are chosen among
        // those that would do for two (TS 38.212, section 6.2.7).
        let first_pilot = pilots.clone().next().unwrap_or(0);
        let after = symbols.clone().filter(|&l| l > first_pilot && !is_pilot(l)).count() * per_symbol;
        let wanted_for = |count| if acks.answers.is_empty() { 0 } else { acks.bits(count, half, after, code.block()) };
        let (mut reserved, mut wanted) = (wanted_for(2), wanted_for(acks.answers.len()));
        let mut said = 0;

        let mut sequence = Gold::new(((rnti.0 as u32) << 15) + pci.get() as u32);
        let from = 12 * grant.first_block;
        let vectors = from / 4..(from + per_symbol) / 4;
        let mut row = Row::ZERO;
        let mut at = 0;
        for l in symbols.clone() {
            if is_pilot(l) {
                // Every other subcarrier stays empty, which leaves the others
                // twice the power. The sequence covers the whole channel.
                let signs: [u8; (6 * MAX_BLOCKS).div_ceil(4)] = signs(number, l, pci.get() as u32, 0);
                let mut values = Row::ZERO;
                kernel::signed(&signs, AMPLITUDE, values.vectors_mut());
                for (i, two) in row.0[from..from + per_symbol].chunks_exact_mut(2).enumerate() {
                    two.copy_from_slice(&[values.0[from / 2 + i], Sample::ZERO]);
                }
                modulator.symbol(&row, l);
                continue;
            }
            // The first bits of all subcarriers come before the second. Four
            // subcarriers take one byte.
            let mut scramble = [0u8; 3 * MAX_BLOCKS];
            let mut signs = [0u8; 3 * MAX_BLOCKS];
            // Sixteen subcarriers at once, as far as that goes.
            let whole = 3 * grant.blocks / 4;
            for (w, (s, c)) in signs.chunks_exact_mut(4).zip(scramble.chunks_exact_mut(4)).take(whole).enumerate() {
                let code = sequence.next_word();
                let (a, b) = (sixteen(at + 16 * w), sixteen(half + at + 16 * w));
                c.copy_from_slice(&code.to_le_bytes());
                s.copy_from_slice(&((a | b << 1) ^ code).to_le_bytes());
            }
            for (i, (s, c)) in signs[..3 * grant.blocks].iter_mut().zip(&mut scramble).enumerate().skip(4 * whole) {
                *c = sequence.next_byte();
                let (a, b) = (sent(at + 4 * i) as usize & 15, sent(half + at + 4 * i) as usize & 15);
                *s = (SPREAD[a] | SPREAD[b] << 1) ^ *c;
            }
            at += per_symbol;

            if l > first_pilot && reserved > 0 {
                let (step, count) = spread(reserved, per_symbol);
                reserved -= 2 * count.min(reserved / 2);
                let (own_step, own_count) = if wanted > 0 { spread(wanted, count) } else { (1, 0) };
                wanted -= 2 * own_count.min(wanted / 2);
                for i in (0..own_count).map(|i| i * own_step * step) {
                    let c = scramble[i / 4] >> (2 * (i % 4));
                    let two = match *acks.answers {
                        // The second bit repeats the first as it is sent.
                        [good] => 3 * ((good as u8 ^ c) & 1),
                        [a, b, ..] => {
                            let code = [a as u8, b as u8, (a ^ b) as u8];
                            said += 2;
                            (code[(said - 2) % 3] | code[(said - 1) % 3] << 1) ^ c & 3
                        }
                        [] => continue,
                    };
                    let s = &mut signs[i / 4];
                    *s = *s & !(3 << (2 * (i % 4))) | two << (2 * (i % 4));
                }
            }
            kernel::signed(&signs, DATA, &mut row.vectors_mut()[vectors.clone()]);
            modulator.symbol(&row, l);
        }
        true
    }
}

/// Four bits with gaps between them.
const SPREAD: [u8; 16] = {
    let mut t = [0; 16];
    let mut i = 0;
    while i < 16 {
        t[i] = (i & 1 | (i & 2) << 1 | (i & 4) << 2 | (i & 8) << 3) as u8;
        i += 1;
    }
    t
};

impl Default for Encoder {
    fn default() -> Self {
        Self::new()
    }
}

/// Each part of a data subcarrier: that of a reference over the square root of
/// 2.
const DATA: i16 = 8192;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::phy::grid::{Slot, Tuning, RECORDING};
    use crate::phy::ldpc::Decoder;
    use crate::phy::ldpc::Kept;
    use crate::phy::pdcch::{Announcement, Region};
    use crate::phy::pdsch::{Block, BYTES_MAX};
    use crate::phy::{Aligned, Spacing, Waveform, EARLY, MAX_SLOT};

    /// Up and downlink look the same, so that the phone can hear itself.
    #[test]
    fn the_receiver_reads_it() {
        let pci = Pci::new(1).unwrap();
        let region = Region::for_tests(pci);
        let tuning = Tuning::new(2_489_000_000, 90);
        let sender = Sender { rnti: Rnti(0x4601), pci, dmrs_position: DmrsPosition::Symbol2 };
        let mut encoder = Box::new(Encoder::new());
        let mut decoder = Box::new(Decoder::new());
        // The region of everyone, which starts with the second block, and that
        // of one phone, with blocks of every width up to the whole channel.
        let (common, own) = (region, region.own());
        let some = [(0, 3, 0, 0), (5, 1, 4, 0), (7, 12, 4, 3), (0, 24, 2, 0)].map(|b| (common, 1, b));
        let wide = (1..=25).flat_map(|n| (0..5).map(move |rate| (own, 0, (25 - n, n, rate, 0))));
        for (region, offset, (first_block, blocks, rate, version)) in some.into_iter().chain(wide) {
            let span = Span { start: 0, symbols: 14 };
            let version = Redundancy::new(version).unwrap();
            let grant = Grant { first_block: first_block + offset, blocks, span, rate, version };
            let message: Vec<u8> = (0..grant.bytes()).map(|i| (i as u8).wrapping_mul(73) ^ 0x5a).collect();
            let mut burst = Box::new(Aligned([Sample::ZERO; RECORDING + EARLY]));
            let mut modulator = Modulator::new(&mut burst.0[EARLY..], tuning);
            assert!(encoder.write(&message, &grant, 7, &sender, Acks::NONE, &mut modulator));

            let mut slot = Box::new(Slot::ZERO);
            slot.load(burst.0[..RECORDING].try_into().unwrap(), 0..14, tuning);
            let place = Announcement { first_block, blocks, time: 0, spread: false, rate, version: version.number() };
            let block = Block::new(place, &region, span).unwrap();
            assert_eq!(block.bytes(), grant.bytes());
            let mut got = [0; BYTES_MAX];
            assert!(
                block.receive(&slot, 7, &region, Rnti(0x4601), &mut decoder, &mut Kept::new(), &mut got).is_some(),
                "{grant:?}"
            );
            assert_eq!(&got[..message.len()], message);
        }
        assert_eq!(MAX_SLOT, RECORDING - 8);
    }

    /// The same in the widest channel the build has room for, with a larger
    /// transform.
    #[test]
    fn the_receiver_reads_it_in_a_wider_channel() {
        let Some(wave) = Waveform::new(Spacing::Khz15, crate::phy::MAX_BLOCKS) else { return };
        let pci = Pci::new(1).unwrap();
        let region = Region::for_tests(pci).in_wave_for_tests(wave).own();
        let tuning = Tuning { wave, ..Tuning::new(2_489_000_000, 90) };
        let sender = Sender { rnti: Rnti(0x4601), pci, dmrs_position: DmrsPosition::Symbol2 };
        let mut encoder = Box::new(Encoder::new());
        let mut decoder = Box::new(Decoder::new());
        let n = wave.blocks();
        for (first_block, blocks, rate) in [(0, n, 0), (n - 6, 6, 2), (n / 2, 10, 4), (3, 20, 1)] {
            let span = Span { start: 0, symbols: 14 };
            let version = Redundancy::FIRST;
            let grant = Grant { first_block, blocks, span, rate, version };
            if grant.size().is_none() {
                continue;
            }
            let message: Vec<u8> = (0..grant.bytes()).map(|i| (i as u8).wrapping_mul(37) ^ 0xa5).collect();
            let mut burst = Box::new(Aligned([Sample::ZERO; RECORDING + EARLY]));
            let mut modulator = Modulator::new(&mut burst.0[EARLY..], tuning);
            assert!(encoder.write(&message, &grant, 7, &sender, Acks::NONE, &mut modulator));

            let mut slot = Box::new(Slot::ZERO);
            slot.load(burst.0[..RECORDING].try_into().unwrap(), 0..14, tuning);
            let place = Announcement { first_block, blocks, time: 0, spread: false, rate, version: 0 };
            let block = Block::new(place, &region, span).unwrap();
            let mut got = [0; BYTES_MAX];
            let miss = block.receive(&slot, 7, &region, Rnti(0x4601), &mut decoder, &mut Kept::new(), &mut got);
            assert!(miss.is_some(), "{grant:?}");
            assert_eq!(&got[..message.len()], message, "{grant:?}");
        }
    }

    #[test]
    fn the_receiver_learns_how_far_off_it_is() {
        let pci = Pci::new(1).unwrap();
        let region = Region::for_tests(pci).own();
        let sender = Sender { rnti: Rnti(0x4601), pci, dmrs_position: DmrsPosition::Symbol2 };
        let span = Span { start: 0, symbols: 14 };
        let tuning = |offset_hz| Tuning::new(2_489_000_000, offset_hz);
        let grant = Grant { first_block: 4, blocks: 6, span, rate: 2, version: Redundancy::FIRST };
        let message = vec![0x5a; grant.bytes()];
        for (hz, late) in [(0, 0i32), (300, 3), (-500, -4), (40, 7)] {
            // It starts with room to be recorded too early or too late.
            let mut burst = Box::new(Aligned([Sample::ZERO; RECORDING + 32]));
            let at = 16;
            let modulated: &mut [Sample] = &mut burst.0[at..];
            let mut modulator = Modulator::new(modulated, tuning(100 + hz));
            assert!(Encoder::new().write(&message, &grant, 7, &sender, Acks::NONE, &mut modulator));
            let from = (at as i32 - EARLY as i32 + late) as usize;
            let mut recording = Box::new([Sample::ZERO; RECORDING]);
            recording.copy_from_slice(&burst.0[from..from + RECORDING]);
            let mut slot = Box::new(Slot::ZERO);
            slot.load(&recording, 0..14, tuning(100));
            let place = Announcement { first_block: 4, blocks: 6, time: 0, spread: false, rate: 2, version: 0 };
            let block = Block::new(place, &region, span).unwrap();
            let mut got = [0; BYTES_MAX];
            let mut decoder = Box::new(Decoder::new());
            let miss = block.receive(&slot, 7, &region, Rnti(0x4601), &mut decoder, &mut Kept::new(), &mut got);
            let miss = miss.expect("the block is good");
            let found = miss.frequency.expect("three symbols").value / 16;
            assert!((found - hz).abs() <= 10, "{hz} Hz: {miss:?}");
            let found = miss.late.expect("a clear symbol").value;
            assert!((found - 256 * late).abs() <= 64, "{late} samples: {miss:?}");
        }
    }
}
