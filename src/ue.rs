//! The phone: what to receive when.

pub mod session;
pub mod tally;
pub mod trial;

use crate::phy::grid::{Slot, Span, Tuning, RECORDING, SYMBOLS};
use crate::phy::ldpc::{Decoder, Kept, Redundancy};
use crate::phy::pdcch::{Announcement, Assignment, Region, Rnti};
use crate::phy::pdsch::{default_span, Block, BYTES_MAX};
use crate::phy::prach::preamble_len;
use crate::phy::pucch::{Place, Report};
use crate::phy::pusch::{Acks, Encoder, Grant, Sender};
use crate::phy::search::{Cell, Search};
use crate::phy::ssb::{self, Sss, SYNC_FIRST, SYNC_LEN};
use crate::phy::track::Pace;
use crate::phy::uplink::{slot_samples, start, Modulator};
use crate::phy::Pci;
use crate::phy::{Aligned, Waveform, EARLY, SLOT};

use crate::radio::{Radio, Sample, SampleTime};
use crate::stack::access::Access;
use crate::stack::mac::{self, Part};
use crate::stack::rrc::{setup_request, Reply};

/// SIB1 comes every 160 ms or more often: pairs of frames in that time.
const PERIOD_PAIRS: usize = 8;
/// Times both places are watched. Something else on the air may cover it.
const SIB1_ROUNDS: usize = 5;

/// A message from the cell.
#[derive(Clone, Debug)]
pub struct Message {
    bytes: [u8; BYTES_MAX],
    len: usize,
}

impl Message {
    /// The message itself.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

/// Memory to receive slots with (about 130 KB). Meant to live in a `static`
/// or on the heap of the host.
pub struct Receiver {
    recording: Aligned<[Sample; RECORDING]>,
    slot: Slot,
    decoder: Decoder,
    encoder: Encoder,
    /// SIB1 was announced, whether or not it could be read.
    announced: bool,
    /// The data of the slot is in `slot` already.
    loaded: bool,
    /// What has not been recorded of the last slot: from when, and where to.
    rest: (SampleTime, core::ops::Range<usize>),
    /// What blocks left that could not be decoded, and which those were.
    kept: [(Transfer, Kept); PROCESSES],
    /// Which of them was used last.
    recent: usize,
    /// When the slots of the cell are, and where its frequency is.
    pace: Pace,
}

/// Samples that the vector units may read past the end of a symbol.
const PAST: usize = 12;

/// Blocks whose failed transmissions are kept.
const PROCESSES: usize = 1;

/// Tells which transmissions are of the same block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Transfer {
    /// Nothing to add to.
    None,
    /// SIB1, at its place in the channel.
    System(Announcement),
    /// A block to one phone: process, and the mark that changes with each new
    /// block.
    Own(Rnti, u8, bool),
}

impl Receiver {
    /// Memory with nothing in it.
    pub const fn new() -> Self {
        Self {
            recording: Aligned([Sample::ZERO; RECORDING]),
            slot: Slot::ZERO,
            decoder: Decoder::new(),
            encoder: Encoder::new(),
            announced: false,
            loaded: false,
            rest: (SampleTime(0), 0..0),
            kept: [const { (Transfer::None, Kept::new()) }; PROCESSES],
            recent: 0,
            pace: Pace::new(1, 0, 0, 0),
        }
    }

    /// Looks for a cell with [`Search::run`] and [`Search::settle`], in this
    /// memory. The recordings are short, so it takes more of them.
    ///
    /// # Errors
    /// Passes on errors of the radio.
    pub fn find<R: Radio>(
        &mut self,
        radio: &mut R,
        search: &mut Search,
        tries: usize,
    ) -> Result<Option<(SampleTime, Cell)>, R::Error> {
        let Some((at, mut cell)) = search.run(radio, &mut self.recording.0[..SLOT], tries)? else {
            return Ok(None);
        };
        search.settle(radio, &mut self.recording.0, at, &mut cell)?;
        Ok(Some((at, cell)))
    }

    /// Goes over to `wave`, with the radio at its rate. False if the radio
    /// cannot run at it.
    ///
    /// # Errors
    /// Passes on errors of the radio.
    pub fn change_wave<R: Radio>(&mut self, radio: &mut R, wave: Waveform) -> Result<bool, R::Error> {
        let rate = wave.sample_rate_hz();
        if rate != radio.sample_rate_hz() && !radio.set_sample_rate_hz(rate)? {
            return Ok(false);
        }
        self.pace = self.pace.in_new_wave(wave);
        (self.rest, self.loaded) = ((SampleTime(0), 0..0), false);
        Ok(true)
    }

    /// The last slot recorded.
    pub fn recording(&self) -> &[Sample; RECORDING] {
        &self.recording.0
    }

    /// Waits for SIB1 of a `cell` that was found in a recording started at
    /// `at`, with the radio meant to be at `centre_hz`. Gives up after 1.6 s,
    /// when both places it may be were looked at five times, or one of them
    /// more often. From here on the cell's time and frequency are followed.
    ///
    /// # Errors
    /// Passes on errors of the radio.
    pub fn sib1<R: Radio>(
        &mut self,
        radio: &mut R,
        at: SampleTime,
        cell: &Cell,
        region: &Region,
        centre_hz: u32,
    ) -> Result<Option<Message>, R::Error> {
        let frame = cell.broadcast.frame;
        // The cell was found at the narrow rate; the region may be wider.
        let start = at.0 as i64 + cell.frame_start as i64;
        self.pace = Pace::new(centre_hz, frame, start, cell.frequency_offset_hz).in_new_wave(region.wave);
        if !self.change_wave(radio, region.wave)? {
            return Ok(None);
        }
        // SIB1 is announced in even frames only.
        let even = frame as u64 + frame as u64 % 2;
        // SIB1 may come in either of two slots in a row, and there is no time
        // to look into one before the other begins. So watch one for a whole
        // period, then the other. The second goes first: the synchronisation
        // block leaves little room in the one it shares.
        let [early, late] = region.slots();
        let mut pairs = 0..;
        let mut number = late;
        for _ in 0..2 * SIB1_ROUNDS {
            self.announced = false;
            for pair in pairs.by_ref().take(PERIOD_PAIRS) {
                let n = 10 * (even + 2 * pair) + number as u64;
                let start = self.pace.slot(n, -(EARLY as i64));
                if start < radio.earliest() {
                    continue;
                }
                radio.receive(start, &mut self.recording.0[..self.pace.wave().slot()])?;
                if let Some(message) = self.system_information(n, region, self.pace.tuning()) {
                    return Ok(Some(message));
                }
            }
            // Once it was announced, it will be there again.
            if !self.announced {
                number = if number == late { early } else { late };
            }
        }
        Ok(None)
    }

    /// Lets slot `n` pass without a connection: follows the cell, and returns
    /// system information if there is any in it.
    ///
    /// # Errors
    /// Passes on errors of the radio.
    pub fn idle<R: Radio>(&mut self, radio: &mut R, link: &Link<'_>, n: u64) -> Result<Option<Message>, R::Error> {
        if !self.record(radio, link, n)? {
            return Ok(None);
        }
        let number = (n % 10) as usize;
        let mut bits = [0; Announcement::BITS];
        let length = link.region.message_bits();
        if link.region.find(&self.slot, number, Rnti::SYSTEM, &mut bits[..length]).is_none() {
            return Ok(None);
        }
        self.fetch(radio)?;
        Ok(self.announced(&bits, n, link.region, self.pace.tuning()))
    }

    /// Looks for system information in a recording of slot `number`, which
    /// starts [`EARLY`] samples before it.
    pub fn in_recording(
        &mut self,
        recording: &[Sample; RECORDING],
        number: usize,
        region: &Region,
        tuning: Tuning,
    ) -> Option<Message> {
        self.recording.0 = *recording;
        self.system_information(number as u64, region, tuning)
    }

    fn system_information(&mut self, n: u64, region: &Region, tuning: Tuning) -> Option<Message> {
        let number = (n % 10) as usize;
        self.loaded = false;
        self.slot.load(&self.recording.0, 0..region.symbols(), tuning);
        let mut bits = [0; Announcement::BITS];
        region.find(&self.slot, number, Rnti::SYSTEM, &mut bits[..region.message_bits()])?;
        self.announced(&bits, n, region, tuning)
    }

    /// Receives the system information that was announced with `bits`.
    fn announced(
        &mut self,
        bits: &[u8; Announcement::BITS],
        n: u64,
        region: &Region,
        tuning: Tuning,
    ) -> Option<Message> {
        self.announced = true;
        let place = Announcement::parse(bits, region.channel)?;
        let span = default_span(place.time, region.dmrs_position)?;
        // The same message comes again and again, in any version.
        let transfer = Transfer::System(Announcement { version: 0, ..place });
        self.block(place, span, n, region, Rnti::SYSTEM, tuning, transfer)
    }

    /// Receives the data block announced in the recorded slot `n`, and adds it to
    /// what came of the same `transfer` before.
    #[allow(clippy::too_many_arguments)]
    fn block(
        &mut self,
        place: Announcement,
        span: Span,
        n: u64,
        region: &Region,
        rnti: Rnti,
        tuning: Tuning,
        transfer: Transfer,
    ) -> Option<Message> {
        let block = Block::new(place, region, span)?;
        if !self.loaded {
            self.slot.load(&self.recording.0, region.symbols()..span.start + span.symbols, tuning);
        }
        crate::ue::tally::mark(b'f', span.symbols as u32);
        let mut message = Message { bytes: [0; BYTES_MAX], len: block.bytes() };
        // The memory of the same process, or else the one used longest ago.
        let same = |t: &Transfer| match (t, &transfer) {
            (Transfer::Own(a, p, _), Transfer::Own(b, q, _)) => (a, p) == (b, q),
            (a, b) => a == b && transfer != Transfer::None,
        };
        // PROCESSES is a setting: with 1 the modulo is a no-op, but stays right for more.
        #[allow(clippy::modulo_one)]
        let next = (self.recent + 1) % PROCESSES;
        let i = self.kept.iter().position(|k| same(&k.0)).unwrap_or(next);
        self.recent = i;
        let (which, kept) = &mut self.kept[i];
        if *which != transfer || transfer == Transfer::None {
            kept.clear();
        }
        *which = transfer;
        let decoder = &mut self.decoder;
        let number = (n % 10) as usize;
        let miss = block.receive(&self.slot, number, region, rnti, decoder, kept, &mut message.bytes)?;
        self.pace.correct(n, &miss);
        Some(message)
    }

    /// Turns all of the recorded slot into subcarriers, so that the recording is
    /// free for something else before its blocks are received.
    fn load_data(&mut self, region: &Region, end: usize) {
        self.slot.load(&self.recording.0, region.symbols()..end.min(SYMBOLS), self.pace.tuning());
        crate::ue::tally::mark(b'f', end as u32);
        self.loaded = true;
    }

    /// Records downlink slot `n` and looks for a message to `rnti` on the
    /// control channel. The whole slot is there if it returns one. Also returns its first element.
    fn listen<R: Radio>(
        &mut self,
        radio: &mut R,
        link: &Link<'_>,
        n: u64,
        rnti: Rnti,
    ) -> Result<Option<([u8; Announcement::BITS], usize)>, R::Error> {
        if !self.record(radio, link, n)? {
            return Ok(None);
        }
        let mut bits = [0; Announcement::BITS];
        let length = link.region.message_bits();
        let Some(element) = link.region.find(&self.slot, (n % 10) as usize, rnti, &mut bits[..length]) else {
            return Ok(None);
        };
        self.fetch(radio)?;
        Ok(Some((bits, element)))
    }

    /// Records the control channel of downlink slot `n` and gets its symbols.
    /// False if the slot is none, or over. The rest comes with
    /// [`fetch`](Self::fetch), as most slots have nothing in it for this phone.
    fn record<R: Radio>(&mut self, radio: &mut R, link: &Link<'_>, n: u64) -> Result<bool, R::Error> {
        // Nothing of an earlier slot is left to fetch: its samples are gone.
        self.rest = (SampleTime(0), 0..0);
        let symbols = link.access.turns.downlink_symbols(n);
        if symbols < link.region.symbols() {
            return Ok(false);
        }
        let at = self.pace.slot(n, -(EARLY as i64));
        // The slot may have been found to start a little earlier while the one
        // before it was still being recorded.
        let missed = radio.earliest().0.saturating_sub(at.0);
        if missed > EARLY as u64 {
            return Ok(false);
        }
        self.loaded = false;
        // Up to the end of the downlink, as an answer may have to leave early
        // in the slot.
        let wave = self.pace.wave();
        let end = start(wave, symbols);
        let control = (start(wave, link.region.symbols()) + PAST).min(end);
        self.rest = (at + control as u64, control..end);
        crate::phy::silence(&mut self.recording.0[end..]);
        radio.receive(at + missed, &mut self.recording.0[missed as usize..control])?;
        self.slot.load(&self.recording.0, 0..link.region.symbols(), self.pace.tuning());
        Ok(true)
    }

    /// Records the rest of the slot, if that has not been done.
    fn fetch<R: Radio>(&mut self, radio: &mut R) -> Result<(), R::Error> {
        self.fetch_until(radio, SYMBOLS)
    }

    /// Records the rest of the slot up to symbol `end`, which is all that is
    /// looked at then, if that has not been done. Samples take time to get.
    fn fetch_until<R: Radio>(&mut self, radio: &mut R, end: usize) -> Result<(), R::Error> {
        let (at, range) = core::mem::take(&mut self.rest);
        let wave = self.pace.wave();
        let stop = if end >= SYMBOLS { range.end } else { (start(wave, end) + PAST).clamp(range.start, range.end) };
        if range.start >= stop {
            self.rest = (at, range);
            return Ok(());
        }
        radio.receive(at, &mut self.recording.0[range.start..stop])?;
        // What is left can still be fetched, for a look at more symbols.
        self.rest = (at + (stop - range.start) as u64, stop..range.end);
        Ok(())
    }

    /// Looks at the synchronisation signals in the recorded slot, where a
    /// block starts in symbol 2 (block 0 of case A), with the cell's grid.
    /// Measures one cell, or finds the strongest of some (see [`Among`]).
    /// `None` only if nothing at all came on those subcarriers.
    pub(crate) fn sync_power<R: Radio>(
        &mut self,
        radio: &mut R,
        region: &Region,
        sss: &Sss,
        among: Among,
    ) -> Result<Option<Heard>, R::Error> {
        let first = ssb::STARTS[0];
        self.fetch_until(radio, first + ssb::SYMBOLS)?;
        let tuning = self.pace.tuning();
        let (pss_row, sss_row) = (first + ssb::PSS_SYMBOL, first + ssb::SSS_SYMBOL);
        self.slot.load(&self.recording.0, pss_row..pss_row + 1, tuning);
        self.slot.load(&self.recording.0, sss_row..sss_row + 1, tuning);
        self.loaded = false;
        let at = region.ssb() + SYNC_FIRST;
        let sync = |l: usize| &self.slot.row(l).0[at..at + SYNC_LEN];
        let (primary, secondary) = (sync(pss_row), sync(sss_row));
        let (w, shift) = products(primary, secondary);
        let level_of = |pci: Pci| referenced(&w, pci, sss);
        let pci = match among {
            Among::Cell(pci) => pci,
            Among::Cells(range, not) => {
                let candidates = range.filter_map(Pci::new).filter(|&p| Some(p) != not);
                match candidates.max_by_key(|&p| level_of(p)) {
                    Some(pci) => pci,
                    None => return Ok(None),
                }
            }
        };
        // Back to full scale: the products were halved `shift` times.
        let z = (level_of(pci) as u128) << (2 * shift);
        let energy = |ys: &[Sample]| {
            ys.iter().map(|y| (y.re as i64 * y.re as i64 + y.im as i64 * y.im as i64) as u64).sum::<u64>()
        };
        let (e2, e4) = (energy(primary), energy(secondary));
        let total = (e2 as u128) * (e4 as u128);
        if z == 0 || total == 0 {
            return Ok(None);
        }
        let share = ((z << 16) / total).min(u32::MAX as u128) as u32;
        // |z| is the power summed over the subcarriers; per subcarrier, and
        // back from the halvings of the transforms.
        let halvings = self.slot.row(pss_row).halvings + self.slot.row(sss_row).halvings;
        let level = quarter_db(z) / 2 - quarter_db(SYNC_LEN as u128) + 12 * halvings as i32;
        Ok(Some(Heard { pci, level, share }))
    }

    /// Calls the cell and asks for a connection, up to the point where the
    /// cell has sent its settings. `identity` is any number that other phones
    /// are not likely to choose. SIB1 has to have been read with
    /// [`sib1`](Self::sib1).
    ///
    /// # Errors
    /// Passes on errors of the radio. How far it came without any is in the
    /// result.
    pub fn connect<R: Radio>(
        &mut self,
        radio: &mut R,
        region: &Region,
        access: &Access,
        identity: u64,
    ) -> Result<Outcome, R::Error> {
        let link = Link { region, access };
        let mut outcome = Outcome::NoAnswer;
        for attempt in 0..access.attempts {
            let random = identity.rotate_right(7 * attempt as u32) ^ attempt as u64;
            let preamble = (random % access.preambles as u64) as u8;
            outcome = self.attempt(radio, &link, preamble, Caller::New(setup_request(identity)))?;
            if matches!(outcome, Outcome::Connected { .. } | Outcome::Rejected) {
                break;
            }
        }
        Ok(outcome)
    }

    /// Calls a cell that the phone was sent to by another, where it is known
    /// as `address`. `random` chooses the preambles. Returns how much earlier
    /// to send there, in steps of 4 samples, once the cell has called the
    /// phone by its address; `None` if it never did. The cell's time and
    /// frequency have to be followed already, see [`follow`](Self::follow).
    ///
    /// # Errors
    /// Passes on errors of the radio.
    pub fn arrive<R: Radio>(
        &mut self,
        radio: &mut R,
        region: &Region,
        access: &Access,
        random: u64,
        address: u16,
    ) -> Result<Option<u16>, R::Error> {
        let link = Link { region, access };
        for attempt in 0..access.attempts {
            let random = random.rotate_right(7 * attempt as u32) ^ attempt as u64;
            let preamble = (random % access.preambles as u64) as u8;
            if let Outcome::Arrived { advance } = self.attempt(radio, &link, preamble, Caller::Known(Rnti(address)))? {
                return Ok(Some(advance));
            }
        }
        Ok(None)
    }

    /// Follows the time and frequency of a `cell` that was found in a
    /// recording started at `at`, on the channel that was followed before.
    pub fn follow(&mut self, at: SampleTime, cell: &Cell) {
        let centre_hz = self.pace.tuning().centre_hz;
        let start = at.0 as i64 + cell.frame_start as i64;
        self.pace = Pace::new(centre_hz, cell.broadcast.frame, start, cell.frequency_offset_hz);
        // Nothing that was kept is of this cell.
        self.kept.iter_mut().for_each(|k| k.0 = Transfer::None);
        self.loaded = false;
    }

    fn attempt<R: Radio>(
        &mut self,
        radio: &mut R,
        link: &Link<'_>,
        preamble: u8,
        who: Caller,
    ) -> Result<Outcome, R::Error> {
        let Link { access, region, .. } = *link;
        // The preamble takes a while to make, so it comes before its time is
        // chosen.
        let wave = self.pace.wave();
        let burst = &mut self.recording.0[..preamble_len(wave)];
        access.occasions.write_in(wave, preamble, burst);
        let first = self.pace.after(radio.now()) + LEAD;
        let Some(sent) = (first..).find(|n| access.occasions.at(n / 10, (n % 10) as usize)) else {
            return Ok(Outcome::NoAnswer);
        };
        radio.transmit(self.pace.slot(sent, -access.advance_in(wave)), burst)?;

        // The answer.
        let caller = Rnti(access.occasions.address());
        let mut answer = None;
        for n in sent + 1..=sent + access.window as u64 {
            let Some((bits, _)) = self.listen(radio, link, n, caller)? else { continue };
            let Some(mut place) = Announcement::parse(&bits, region.channel) else { continue };
            // Always a first transmission; other bits are in the place of the
            // version.
            place.version = 0;
            let Some(span) = access.downlink[place.time as usize] else { continue };
            let Some(block) = self.block(place, span, n, region, caller, self.pace.tuning(), Transfer::None) else {
                continue;
            };
            if let Ok(Some(a)) = mac::Answer::find(block.bytes(), preamble) {
                answer = Some((n, a));
                break;
            }
        }
        let Some((answered, answer)) = answer else { return Ok(Outcome::NoAnswer) };

        // The request, in the block that came with the answer.
        let advance = access.advance_in(region.wave) + region.wave.timing_step() * answer.advance as i64;
        let address = Rnti(answer.address);
        let unheard = Outcome::NotHeard { address: answer.address, advance: answer.advance };
        let Some((span, delay)) = access.uplink[answer.time as usize] else { return Ok(unheard) };
        // Only as many bits count as the channel needs.
        let blocks = answer.blocks as usize & riv_mask(access.blocks);
        let Some(grant) = Grant::new(blocks, access.blocks, span, answer.rate, Redundancy::FIRST) else {
            return Ok(unheard);
        };
        // This one gets two slots more to prepare (TS 38.214, table
        // 6.1.2.1.1-5).
        let n = answered + delay as u64 + 2;
        let mut wrapped = [0; 16];
        let length = match who {
            Caller::New(request) => {
                wrapped[..8].copy_from_slice(&mac::request(request));
                8
            }
            // Who it is, and that it has something to say.
            Caller::Known(own) => {
                let length = grant.bytes().min(wrapped.len());
                let mut block = mac::Builder::new(&mut wrapped[..length]);
                block.address(own.0);
                block.waiting(0, 16);
                block.finish();
                length
            }
        };
        let message = &wrapped[..length.min(grant.bytes())];
        let number = (n % 10) as usize;
        let sender = Sender { rnti: address, pci: region.pci(), dmrs_position: region.dmrs_position };
        let symbols = slot_samples(self.pace.wave(), span.start..span.start + span.symbols);
        let at = self.pace.slot(n, symbols.start as i64 - advance);
        let tuning = self.pace.tuning();
        let Self { encoder, recording, .. } = self;
        let mut written = true;
        // The symbols follow each other without a gap.
        radio.transmit_as_made(at, &mut recording.0, symbols, &mut |slot, tell| {
            written = encoder.write(
                message,
                &grant,
                number,
                &sender,
                Acks::NONE,
                &mut Modulator::new(slot, tuning).telling(tell),
            );
            written
        })?;
        if !written {
            return Ok(unheard);
        }
        let request = match who {
            Caller::New(request) => request,
            Caller::Known(own) => {
                // The cell has heard who it is when it calls it by its address.
                for n in n + 1..=n + access.contention as u64 {
                    if self.listen(radio, link, n, own)?.is_some() {
                        return Ok(Outcome::Arrived { advance: answer.advance });
                    }
                }
                return Ok(unheard);
            }
        };

        // Whom the cell heard, and its settings. They may come together or
        // one after the other.
        let mut heard = false;
        let mut last = None;
        for n in n + 1..=n + access.contention as u64 {
            let Some((bits, element)) = self.listen(radio, link, n, address)? else { continue };
            let Some(assignment) = Assignment::parse(&bits, element, region) else {
                continue;
            };
            let place = assignment.place;
            let Some(span) = access.downlink[place.time as usize] else { continue };
            // A block that was good already is sent again if the answer got
            // lost. It only has to be answered again.
            let this = (assignment.process, assignment.new_data);
            let block = if last == Some(this) {
                None
            } else {
                let transfer = Transfer::Own(address, assignment.process, assignment.new_data);
                let Some(block) = self.block(place, span, n, region, address, self.pace.tuning(), transfer) else {
                    continue;
                };
                Some(block)
            };
            last = Some(this);
            let mut setup = None;
            for part in mac::parts(block.as_ref().map_or(&[], |b| b.bytes())) {
                match part {
                    Part::Contention(whom) if whom == request => heard = true,
                    // Someone else with the same preamble: try again.
                    Part::Contention(_) => return Ok(unheard),
                    Part::Common(message) if heard => setup = Some(message),
                    _ => {}
                }
            }
            self.answer(radio, link, n, &assignment, advance)?;
            match setup.and_then(|m| Some((Reply::parse(m)?, m))) {
                Some((Reply::Reject, _)) => return Ok(Outcome::Rejected),
                Some((Reply::Setup(transaction), m)) => {
                    let mut settings = Message { bytes: [0; BYTES_MAX], len: m.len() };
                    settings.bytes[..m.len()].copy_from_slice(m);
                    let advance = answer.advance;
                    return Ok(Outcome::Connected { address: answer.address, advance, transaction, settings });
                }
                None => {}
            }
        }
        Ok(unheard)
    }

    /// Tells the cell that a block received in slot `n` was good.
    fn answer<R: Radio>(
        &mut self,
        radio: &mut R,
        link: &Link<'_>,
        n: u64,
        assignment: &Assignment,
        advance: i64,
    ) -> Result<(), R::Error> {
        let n = n + assignment.delay as u64;
        let Access { resources, hopping_id, .. } = *link.access;
        let place = Place::common(resources, assignment.resource, link.region.pci(), hopping_id, link.access.blocks);
        let Some(place) = place else { return Ok(()) };
        crate::phy::silence(&mut self.recording.0);
        let mut modulator = Modulator::new(&mut self.recording.0, self.pace.tuning());
        let symbols = place.write((n % 10) as usize, Report { answers: &[true], request: false }, &mut modulator);
        let samples = slot_samples(self.pace.wave(), symbols.start..symbols.end);
        radio.transmit(self.pace.slot(n, samples.start as i64 - advance), &self.recording.0[samples])
    }
}

/// Slots between choosing the time of a preamble and sending it.
const LEAD: u64 = 4;

/// How far a call came.
#[derive(Clone, Debug)]
// Without a heap there is nowhere else to put the message.
#[allow(clippy::large_enum_variant)]
pub enum Outcome {
    /// The cell did not answer the preamble.
    NoAnswer,
    /// A cell that the phone was sent to has heard who it is.
    Arrived {
        /// How much earlier to send, in steps of 4 samples.
        advance: u16,
    },
    /// The cell answered the preamble, and not the request.
    NotHeard {
        /// Address the cell gave the phone.
        address: u16,
        /// How much earlier to send, in steps of 4 samples.
        advance: u16,
    },
    /// The cell has no room.
    Rejected,
    /// The cell set up a connection.
    Connected {
        /// Address of the phone in the cell.
        address: u16,
        /// How much earlier to send, in steps of 4 samples.
        advance: u16,
        /// Number to put into the answer.
        transaction: u8,
        /// The message with the settings.
        settings: Message,
    },
}

/// Who calls a cell.
#[derive(Clone, Copy)]
enum Caller {
    /// A phone without a connection, with its request for one.
    New([u8; 6]),
    /// A phone that the cell expects, by its address there.
    Known(Rnti),
}

/// What stays the same during a connection.
#[derive(Clone, Copy)]
pub struct Link<'a> {
    /// Where the cell keeps its first control region.
    pub region: &'a Region,
    /// How the cell is called, and who sends when.
    pub access: &'a Access,
}

impl Default for Receiver {
    fn default() -> Self {
        Self::new()
    }
}

/// Which cells [`Receiver::sync_power`] looks at.
#[derive(Clone, Debug)]
pub(crate) enum Among {
    /// This one.
    Cell(Pci),
    /// Those of these numbers that are not the one given. All 1007 at once
    /// take too long for a phone between two slots; a part at a time does not.
    Cells(core::ops::Range<u16>, Option<Pci>),
}

/// A cell measured by [`Receiver::sync_power`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Heard {
    pub pci: Pci,
    /// The power of its secondary signal per subcarrier, in quarter decibels
    /// on the receiver's own scale (SS-RSRP up to a constant).
    pub level: i32,
    /// Its share of what came on those subcarriers, in 2^-16, by
    /// Cauchy-Schwarz: up to 1 for a cell alone, about 1/127 for noise, up to
    /// some 1/20 for the best of all the cells there are with no cell there.
    /// Independent of the receiver's gain, so the best of several parts can be
    /// told.
    pub share: u32,
}

impl Heard {
    /// Whether it stands out from noise and the other cells: a share of 1/8.
    pub(crate) fn found(&self) -> bool {
        self.share >= 1 << 13
    }

    /// Whether a cell known to be there was really heard: a share of 1/32.
    /// Now and then the samples of the synchronisation signals hold nothing
    /// of the cell, and its level reads 40 dB low; this tells those apart.
    pub(crate) fn heard(&self) -> bool {
        self.share >= 1 << 11
    }
}

/// y₂·conj(y₁) on each subcarrier of the synchronisation signals: the
/// secondary signal received as `y₂`, turned back by the channel the primary
/// one shows (`y₁`). Halved as often as it takes for the sum over all
/// subcarriers to fit in an i32 (the second result), and no more, so that a
/// weak cell keeps its bits: the search goes through 1007 cells with these,
/// in 32 bits on the phone.
/// The bits of the frequency field of an answer to a preamble that hold the
/// blocks of message 3, in a channel of `channel` blocks (TS 38.213, section
/// 8.3): as many as a start and length among them need.
fn riv_mask(channel: usize) -> usize {
    let combinations = channel * (channel + 1) / 2;
    (1 << combinations.next_power_of_two().trailing_zeros()) - 1
}

fn products(primary: &[Sample], secondary: &[Sample]) -> ([(i32, i32); SYNC_LEN], u32) {
    let full: [(i64, i64); SYNC_LEN] = core::array::from_fn(|k| {
        let (y1, y2) = (primary[k], secondary[k]);
        let (a, b, c, d) = (y2.re as i64, y2.im as i64, y1.re as i64, y1.im as i64);
        (a * c + b * d, b * c - a * d)
    });
    let largest = full.iter().map(|&(x, y)| x.unsigned_abs().max(y.unsigned_abs())).max().unwrap_or(0);
    // 127 of them under 2^30.
    let shift = (64 - largest.leading_zeros()).saturating_sub(23);
    (full.map(|(x, y)| ((x >> shift) as i32, (y >> shift) as i32)), shift)
}

/// |Σ p·s·y₂·conj(y₁)|² for cell `pci`, with its primary signal `p` and
/// secondary `s`, from [`products`]. Each subcarrier's channel is taken from
/// the primary signal, so the sum is coherent whatever the timing within the
/// cyclic prefix, and |…| is the power of the cell summed over the
/// subcarriers.
fn referenced(w: &[(i32, i32); SYNC_LEN], pci: Pci, sss: &Sss) -> u64 {
    let pss = ssb::pss(pci.get() % 3);
    let (mut re, mut im) = (0i32, 0i32);
    for ((p, s), &(x, y)) in pss.iter().zip(sss.sequence(pci)).zip(w) {
        if *p == s {
            (re, im) = (re + x, im + y);
        } else {
            (re, im) = (re - x, im - y);
        }
    }
    (re as i64 * re as i64 + im as i64 * im as i64) as u64
}

/// 40·log10(x): quarter decibels of a power, to about a tenth of a decibel.
fn quarter_db(x: u128) -> i32 {
    if x == 0 {
        return i32::MIN / 2;
    }
    let whole = 127 - x.leading_zeros();
    // The fraction of log2 taken as the fraction of the mantissa, which is
    // never off by more than 0.09.
    let fraction = if whole >= 8 { (x >> (whole - 8)) & 0xff } else { (x << (8 - whole)) & 0xff } as i64;
    let log2_256 = (whole as i64) * 256 + fraction;
    // 40·log10(2) = 12.0412, in 256ths of a 256th.
    ((log2_256 * 3083) >> 16) as i32
}

#[cfg(test)]
mod measure_tests {
    use super::*;
    use crate::phy::grid::symbol_start;
    use crate::phy::pbch::{Broadcast, DmrsPosition, Mib, Spacing};
    use crate::phy::testgen::{recording, Scene};

    /// Takes nothing from the air: the recording is put in place by hand.
    struct Still;
    impl Radio for Still {
        type Error = ();
        fn now(&self) -> SampleTime {
            SampleTime(0)
        }
        fn receive(&mut self, _: SampleTime, _: &mut [Sample]) -> Result<(), ()> {
            Ok(())
        }
        fn transmit(&mut self, _: SampleTime, _: &[Sample]) -> Result<(), ()> {
            Ok(())
        }
    }

    fn scene(pci: u16, level: f64, seed: u64) -> Scene {
        Scene {
            pci: Pci::new(pci).unwrap(),
            broadcast: Broadcast {
                frame: 3,
                mib: Mib {
                    common_spacing: Spacing::Khz15,
                    ssb_subcarrier_offset: 6,
                    dmrs_position: DmrsPosition::Symbol2,
                    sib1_config: 0x5a,
                    barred: false,
                    reselection_allowed: true,
                },
            },
            position: ssb::Position { index: 0, second_half: false },
            // The block from subcarrier 30 of the grid, as in Region::for_tests.
            ssb_offset: 0,
            start: symbol_start(crate::phy::Waveform::NARROW, ssb::STARTS[0]) + crate::phy::EARLY,
            offset_hz: 0.0,
            snr_db: 30.0,
            level,
            seed,
        }
    }

    /// Cell 1 and, 1 dB weaker, cell 2 on the same symbols: harder than cells
    /// half a frame apart, whose blocks do not meet.
    fn two_cells() -> Box<Receiver> {
        let mut receiver = Box::new(Receiver::new());
        let a = recording(&scene(1, 4_000.0, 1), RECORDING);
        let b = recording(&scene(2, 3_565.0, 2), RECORDING);
        for (out, (x, y)) in receiver.recording.0.iter_mut().zip(a.iter().zip(&b)) {
            *out = Sample::new(x.re.saturating_add(y.re), x.im.saturating_add(y.im));
        }
        receiver
    }

    #[test]
    fn levels_of_two_cells_on_the_same_symbols() {
        let mut r = two_cells();
        let region = Region::for_tests(Pci::new(1).unwrap());
        let sss = Sss::new();
        let cell = |n| Among::Cell(Pci::new(n).unwrap());
        let one = r.sync_power(&mut Still, &region, &sss, cell(1)).unwrap().unwrap();
        let two = r.sync_power(&mut Still, &region, &sss, cell(2)).unwrap().unwrap();
        // 1 dB is 4 quarters; the other cell adds a little to each.
        assert!((one.level - two.level - 4).abs() <= 3, "{one:?} {two:?}");
        // Looked for among all cells but the serving one: the other.
        let found = r.sync_power(&mut Still, &region, &sss, Among::Cells(0..1008, Pci::new(1))).unwrap().unwrap();
        assert_eq!(found.pci.get(), 2);
        assert!(found.found());
        // And in parts, the best part.
        let parts: Vec<Heard> = (0..8)
            .filter_map(|k| {
                r.sync_power(&mut Still, &region, &sss, Among::Cells(k * 126..(k + 1) * 126, Pci::new(1))).unwrap()
            })
            .collect();
        let best = parts.iter().max_by_key(|h| h.share).unwrap();
        assert_eq!(best.pci.get(), 2);
    }

    #[test]
    fn nothing_is_found_in_noise() {
        let mut r = Box::new(Receiver::new());
        let hiss: Vec<Sample> = recording(&Scene { snr_db: -40.0, ..scene(5, 100.0, 3) }, RECORDING);
        r.recording.0.copy_from_slice(&hiss[..RECORDING]);
        let region = Region::for_tests(Pci::new(1).unwrap());
        let heard = r.sync_power(&mut Still, &region, &Sss::new(), Among::Cells(0..1008, Pci::new(1))).unwrap();
        assert!(!heard.is_some_and(|h| h.found()), "{heard:?}");
    }

    #[test]
    fn quarter_decibels() {
        assert_eq!(quarter_db(1), 0);
        assert!((quarter_db(100) - 80).abs() <= 1);
        assert!((quarter_db(1 << 40) - 482).abs() <= 1);
    }
}
