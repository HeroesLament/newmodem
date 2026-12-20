//! A phone with a connection: every slot, what to hear, what to say, and the
//! messages that this carries.

use super::{start, Link, Message, Receiver, Transfer};
use crate::crypto::aes::Aes;
use crate::crypto::sha256::{derive, Hash};
use crate::phy::grid::Span;
use crate::phy::ldpc::Redundancy;
use crate::phy::pdcch::{Announcement, Assignment, Permission, Region, Rnti};
use crate::phy::pucch::Report;
use crate::phy::pusch::{Acks, Grant, Sender};
use crate::phy::pdsch::BYTES_MAX;
use crate::phy::uplink::Modulator;
use crate::phy::{EARLY, SLOT};
use crate::radio::Radio;
use crate::stack::mac::{self, Builder, Part};
use crate::stack::nas::{short, Nas, Sim, State};
use crate::stack::packet::Packet;
use crate::stack::pdcp::{Bearer, Keys};
use crate::stack::rlc;
use crate::stack::rrc::{self, Command, Move, Settings};
use crate::stack::schema::Tag;

/// Fewest slots between a slot and the first one whose burst it can still
/// change. No cell that this phone can follow asks for less.
const NOTICE: u64 = 4;
/// Most of them that are made use of.
const NOTICE_MOST: u64 = 8;
/// Slots planned ahead.
const AHEAD: usize = 32;
/// Uplink blocks kept in case the cell wants one again.
const KEPT: usize = 4;
/// Calls to this phone in one slot.
const CALLS: usize = 4;
/// Samples in one step of the timing advance.
const STEP: i64 = 4;
/// Logical channel of control messages.
const CONTROL: u8 = 1;

/// What happened.
#[derive(Clone, Debug)]
#[allow(clippy::large_enum_variant)]
pub enum Event {
    /// The network and the phone are this far.
    Network(State),
    /// The cell signs, and perhaps encrypts, its messages now.
    Secure,
    /// There is a bearer for data.
    Bearer,
    /// A packet arrived.
    Packet(Packet),
    /// The cell ended the connection.
    Released,
    /// The cell sends the phone on to the cell with this identity.
    Moving(u16),
    /// The cell it was sent to has heard the phone.
    Moved {
        /// How far that cell is from where the radio was tuned, in hertz.
        offset_hz: i32,
        /// How much earlier to send there, in steps of 4 samples.
        advance: u16,
    },
}

/// The chain of keys for cells.
#[derive(Clone)]
struct Chain {
    /// The key for this cell.
    cell: Hash,
    /// The link that the network gave last, and its number, 0 to 7. The key
    /// for the first cell stands in for link 0.
    link: Hash,
    number: u8,
}

/// What to send in one slot.
#[derive(Clone, Copy, Default)]
struct Plan {
    grant: Option<(Permission, Span)>,
    answers: [bool; 2],
    count: usize,
    resource: usize,
}

/// An uplink block that was sent.
struct Sent {
    process: u8,
    new_data: bool,
    block: [u8; BYTES_MAX],
}

/// The link and the protection of one bearer.
struct Pipe {
    link: rlc::Link,
    bearer: Bearer,
}

/// A connection (about 20 KB).
pub struct Session {
    rnti: Rnti,
    /// Samples by which everything is sent early.
    advance: i64,
    settings: Settings,
    nas: Nas,
    asked_for_session: bool,
    control: Pipe,
    data: Option<Pipe>,
    data_keys: Option<Hash>,
    plans: [Plan; AHEAD],
    sent: [Sent; KEPT],
    last_sent: usize,
    /// For each process, the last block: its mark, and whether it was good.
    received: [Option<(bool, bool)>; 16],
    released: bool,
    /// Slots from a call to the first burst it may be about. Starts with what
    /// the cell said of its permissions: one that plans these far ahead also
    /// waits that long for answers. If not, it is found out.
    notice: u64,
    /// The last slot whose burst has been decided.
    said: u64,
    /// Where the time goes, for finding out: slots with nothing for this
    /// phone, with a permission, and with a block; and the samples spent in
    /// them on hearing, fetching, blocks that are due, deciding what to send,
    /// of that making the block, other blocks, and reading.
    #[doc(hidden)]
    pub spent: [(u32, [u32; 7]); 3],
    permitted: bool,
    filling: u32,
    chain: Option<Chain>,
    /// Number of the encryption in use, 0 for none.
    cipher: u8,
    /// An order to move to another cell that has not been carried out yet.
    moving: Option<Move>,
}

impl Session {
    /// Goes on after [`Outcome::Connected`](super::Outcome::Connected) with
    /// what is in it.
    ///
    /// # Errors
    /// Fails if the cell wants something this phone does not know, and says
    /// what, or if the settings cannot be read.
    pub fn new(
        link: &Link<'_>,
        address: u16,
        advance: u16,
        transaction: u8,
        settings: &[u8],
        sim: Sim,
    ) -> Result<Self, Option<Tag>> {
        let pci = link.region.pci();
        let mut s = Settings::new(pci);
        s.start(settings).map_err(|_| None)?;
        if s.unsupported.is_some() {
            return Err(s.unsupported);
        }
        let nas = Nas::new(sim);
        let mut control = Pipe { link: rlc::Link::new(12), bearer: Bearer::new(1, None, Keys::default()) };
        let first = rrc::setup_complete(transaction, &nas.register());
        control.link.send(&control.bearer.wrap(&first));
        Ok(Self {
            rnti: Rnti(address),
            advance: link.access.advance as i64 + STEP * advance as i64,
            settings: s,
            nas,
            asked_for_session: false,
            control,
            data: None,
            data_keys: None,
            plans: [Plan::default(); AHEAD],
            sent: core::array::from_fn(|_| Sent { process: 255, new_data: false, block: [0; BYTES_MAX] }),
            last_sent: 0,
            received: [None; 16],
            released: false,
            notice: {
                let shortest = link.access.uplink.iter().flatten().map(|u| u.1 as u64).min();
                shortest.unwrap_or(NOTICE).clamp(NOTICE, NOTICE_MOST)
            },
            said: 0,
            spent: [(0, [0; 7]); 3],
            permitted: false,
            filling: 0,
            chain: None,
            cipher: 0,
            moving: None,
        })
    }

    /// What this phone did not know, if the cell asked for something such.
    pub fn unsupported(&self) -> Option<Tag> {
        self.settings.unsupported
    }

    /// How far the phone is with the network.
    pub fn state(&self) -> State {
        self.nas.state()
    }

    /// The address that the cell knows the phone by (C-RNTI).
    pub fn address(&self) -> u16 {
        self.rnti.0
    }

    /// An order to move to another cell, once: everything is ready for that
    /// cell, and waits for [`arrived`](Self::arrived).
    pub fn moving(&mut self) -> Option<Move> {
        self.moving.take()
    }

    /// The phone has called the cell it was sent to, which answered with how
    /// much earlier to send, as [`Outcome::Connected`](super::Outcome::Connected) has it.
    pub fn arrived(&mut self, link: &Link<'_>, advance: u16) {
        self.advance = link.access.advance as i64 + STEP * advance as i64;
        // Slots are counted anew there.
        self.said = 0;
    }

    /// Gets everything ready for another cell (TS 38.331, section 5.3.5.5.2):
    /// keys, and all links from their start. False if the keys cannot be made.
    fn leave(&mut self, to: &Move) -> bool {
        let Some(mut chain) = self.chain.clone() else { return false };
        // From the link with the number the cell names, or, if that is the
        // one in use, from the key of this cell (TS 33.501, section 6.9.2.3).
        let mut from = chain.cell;
        if let Some(number) = to.hop.filter(|&n| n != chain.number) {
            while chain.number != number {
                let Some(next) = self.nas.hop(&chain.link) else { return false };
                (chain.link, chain.number) = (next, (chain.number + 1) % 8);
            }
            from = chain.link;
        }
        chain.cell = derive(&from, 0x70, [&to.pci.to_be_bytes(), &to.block.to_be_bytes()[1..]]);
        let cell = chain.cell;
        self.chain = Some(chain);
        let key = |kind: u8| Aes::new(&short(&derive(&cell, 0x69, [&[kind], &[2]])));
        let encrypted = self.cipher == 2;

        self.rnti = Rnti(to.address);
        self.control.link.again(false);
        self.control.bearer.again(Keys { integrity: Some(key(4)), cipher: encrypted.then(|| key(3)) });
        if let Some(pipe) = &mut self.data {
            // Packets keep their numbers. What is encrypted with the old key
            // cannot be sent again as it is.
            pipe.link.again(!encrypted);
            pipe.bearer.secure(Keys { integrity: None, cipher: encrypted.then(|| key(5)) });
        }
        self.data_keys = encrypted.then_some(cell);
        // Nothing of what was going on with the old cell counts.
        self.plans = [Plan::default(); AHEAD];
        self.sent.iter_mut().for_each(|s| s.process = 255);
        self.received = [None; 16];
        true
    }

    /// Sends a `packet` to the internet. False if there is no bearer, or too
    /// much is waiting.
    pub fn send(&mut self, packet: &[u8]) -> bool {
        let (Some(pipe), Some(settings)) = (&mut self.data, self.settings.data) else { return false };
        let mut p = Packet::new();
        if settings.class.0 {
            // Data, of the first class.
            p.add(&[0x81]);
        }
        p.add(packet);
        pipe.link.send(&pipe.bearer.wrap(&p))
    }

    /// The first slot to go on with.
    pub fn first_slot<R: Radio>(receiver: &Receiver, radio: &R) -> u64 {
        // A recording starts a little before its slot.
        receiver.pace.after(crate::radio::SampleTime(radio.now().0.saturating_sub(EARLY as u64 + 1)))
    }

    /// Lets slot `n` pass. Slots have to come one after the other. Tells
    /// `happened` what it brings.
    ///
    /// # Errors
    /// Passes on errors of the radio.
    pub fn slot<R: Radio>(
        &mut self,
        radio: &mut R,
        receiver: &mut Receiver,
        link: &Link<'_>,
        n: u64,
        happened: &mut dyn FnMut(Event),
    ) -> Result<(), R::Error> {
        let mut blocks = [const { None }; CALLS];
        let mut calls = [None; CALLS];
        let recorded = receiver.record(radio, link, n)?;
        let mut times = [radio.now().0; 7];
        (self.permitted, self.filling) = (false, 0);
        if recorded {
            calls = self.hear(receiver, link, n);
        }
        times[1] = radio.now().0;
        if calls.iter().any(Option::is_some) {
            receiver.fetch(radio)?;
        }
        times[2] = radio.now().0;
        // Blocks whose answer is due next go first, then what has to leave.
        // The other blocks have time, if the cell gives it. Reading messages
        // may take a while, when keys have to be made, and comes last.
        for (_, a) in calls.iter().flatten() {
            self.notice = self.notice.min(a.delay as u64).max(NOTICE);
        }
        let notice = self.notice;
        let due = |a: &Assignment| a.delay as u64 <= notice;
        for (call, block) in calls.iter().zip(&mut blocks) {
            if let Some((region, a)) = call.as_ref().filter(|c| due(&c.1)) {
                *block = self.take(receiver, link, n, region, a);
            }
        }
        times[3] = radio.now().0;
        // That needs the memory of the recording, so what is still to be read
        // has to be taken out of it before.
        if let Some((region, _)) = calls.iter().flatten().find(|c| !due(&c.1)) {
            receiver.load_data(region);
        }
        // After a start, or if the notice has changed, there may be more than
        // one slot to decide, or none.
        let first = (self.said + 1).max(n + NOTICE);
        for m in first..=n + notice {
            self.say(radio, receiver, link, m)?;
            self.said = m;
        }
        times[4] = radio.now().0;
        for (call, block) in calls.iter().zip(&mut blocks) {
            if let Some((region, a)) = call.as_ref().filter(|c| !due(&c.1)) {
                *block = self.take(receiver, link, n, region, a);
            }
        }
        times[5] = radio.now().0;
        blocks.iter().flatten().for_each(|block| self.read(block.bytes(), happened));
        times[6] = radio.now().0;
        let kind = if calls.iter().any(Option::is_some) { 2 } else { self.permitted as usize };
        let (count, spent) = &mut self.spent[kind];
        *count += 1;
        let took = |i: usize| (times[i + 1] - times[i]) as u32;
        for (spent, took) in spent.iter_mut().zip([took(0), took(1), took(2), took(3), self.filling, took(4), took(5)]) {
            *spent += took;
        }
        Ok(())
    }

    /// Looks for calls to this phone in the recorded slot `n`. Plans what it
    /// may send, and returns what there is to receive, with the region that
    /// said so.
    fn hear(&mut self, receiver: &Receiver, link: &Link<'_>, n: u64) -> [Option<(Region, Assignment)>; CALLS] {
        // They come in its own region, and, as long as the cell is not sure
        // that it knows, in the common one.
        let mut calls = [None; CALLS];
        let mut calls_seen = [None; CALLS];
        let mut count = 0;
        let own = link.region.own();
        for region in [&own, link.region] {
            if count > 0 {
                break;
            }
            let mut bits = [0; Announcement::BITS];
            region.each(&receiver.slot, (n % 10) as usize, self.rnti, &mut bits, |bits, element| {
                if let (Some(call), Ok(bits)) = (calls.get_mut(count), bits.try_into()) {
                    let bits: [u8; Announcement::BITS] = bits;
                    // A large message can sometimes be read from its half.
                    if calls_seen.contains(&Some((bits, element))) {
                        return false;
                    }
                    calls_seen[count] = Some((bits, element));
                    *call = Some((*region, bits, element));
                    count += 1;
                }
                false
            });
        }
        calls.map(|call| {
            let (region, bits, element) = call?;
            if let Some(p) = Permission::parse(&bits) {
                if let Some((span, delay)) = link.access.uplink[p.time] {
                    self.plans[(n + delay as u64) as usize % AHEAD].grant = Some((p, span));
                    self.permitted = true;
                }
                return None;
            }
            Assignment::parse(&bits, element, &region).map(|a| (region, a))
        })
    }

    /// Receives a block and plans the answer. Returns it if it is good and new.
    fn take(
        &mut self,
        receiver: &mut Receiver,
        link: &Link<'_>,
        n: u64,
        region: &Region,
        a: &Assignment,
    ) -> Option<Message> {
        let known = self.received[a.process as usize] == Some((a.new_data, true));
        let mut good = known;
        let mut new = None;
        if !known {
            let span = link.access.downlink[a.place.time as usize];
            let transfer = Transfer::Own(self.rnti, a.process, a.new_data);
            new = span.and_then(|span| receiver.block(a.place, span, n, region, self.rnti, receiver.pace.tuning(), transfer));
            good = new.is_some();
            self.received[a.process as usize] = Some((a.new_data, good));
        }
        let plan = &mut self.plans[(n + a.delay as u64) as usize % AHEAD];
        if plan.count < 2 {
            plan.answers[plan.count] = good;
            plan.count += 1;
        }
        plan.resource = a.resource % 8;
        new
    }

    /// Hands the parts of a block to whom they are for.
    fn read(&mut self, block: &[u8], happened: &mut dyn FnMut(Event)) {
        for part in mac::parts(block) {
            let (channel, bytes) = match part {
                Part::Other(channel, bytes) => (channel, bytes),
                Part::Advance(steps) => {
                    self.advance += STEP * steps as i64;
                    continue;
                }
                _ => continue,
            };
            if channel == CONTROL {
                let Some(packet) = self.control.link.receive(bytes) else { continue };
                let Some(message) = self.control.bearer.unwrap(&packet) else { continue };
                self.obey(&packet, &message, happened);
            } else if self.settings.data.is_some_and(|d| d.channel == channel) {
                let Some(pipe) = &mut self.data else { continue };
                let Some(packet) = pipe.link.receive(bytes) else { continue };
                let Some(packet) = pipe.bearer.unwrap(&packet) else { continue };
                let head = self.settings.data.is_some_and(|d| d.class.1) as usize;
                happened(Event::Packet(Packet::from(packet.get(head..).unwrap_or(&[]))));
            }
        }
    }

    /// Does what a control message says.
    fn obey(&mut self, packet: &[u8], message: &[u8], happened: &mut dyn FnMut(Event)) {
        let Ok(command) = Command::parse(message, &mut self.settings) else { return };
        match command {
            Command::Secure { transaction, cipher, integrity } => {
                let Some(cell) = self.nas.cell_key() else { return };
                let key = |kind: u8, algorithm: u8| Aes::new(&short(&derive(&cell, 0x69, [&[kind], &[algorithm]])));
                let sign = key(4, 2);
                // AES, or no encryption.
                if integrity != 2 || !matches!(cipher, 0 | 2) || !self.control.bearer.was_signed(packet, &sign) {
                    return;
                }
                // The answer is signed, and what follows is encrypted too.
                self.control.bearer.secure(Keys { integrity: Some(sign.clone()), cipher: None });
                self.tell(&rrc::secured(transaction));
                let own = (cipher == 2).then(|| key(3, 2));
                self.control.bearer.secure(Keys { integrity: Some(sign), cipher: own });
                self.data_keys = (cipher == 2).then_some(cell);
                self.chain = Some(Chain { cell, link: cell, number: 0 });
                self.cipher = cipher;
                happened(Event::Secure);
            }
            Command::Enquiry(transaction) => self.tell(&rrc::capabilities(transaction)),
            Command::Reconfigured(transaction, inner, moved) => {
                if let Some(to) = moved {
                    // The answer is the first thing the new cell hears.
                    if !self.leave(&to) {
                        return;
                    }
                    self.moving = Some(to);
                    happened(Event::Moving(to.pci));
                }
                self.tell(&rrc::reconfigured(transaction));
                if let (Some(d), None) = (self.settings.data, &self.data) {
                    if d.channel > 0 && d.bearer > 0 {
                        let cipher = self.data_keys.map(|k| Aes::new(&short(&derive(&k, 0x69, [&[5], &[2]]))));
                        let keys = Keys { integrity: None, cipher };
                        let bearer = Bearer::new(d.bearer, Some(d.packet_width), keys);
                        self.data = Some(Pipe { link: rlc::Link::new(d.link_width), bearer });
                        happened(Event::Bearer);
                    }
                }
                if let Some(inner) = &inner {
                    self.network(inner, happened);
                }
            }
            Command::Information(inner) => self.network(&inner, happened),
            Command::Release => {
                self.released = true;
                happened(Event::Released);
            }
            Command::Other => {}
        }
    }

    /// Passes on a message from the network, and the answer.
    fn network(&mut self, message: &[u8], happened: &mut dyn FnMut(Event)) {
        let before = self.nas.state();
        if let Some(answer) = self.nas.receive(message) {
            self.tell(&rrc::information(&answer));
        }
        let state = self.nas.state();
        if state != before {
            happened(Event::Network(state));
        }
        if state == State::Registered && !self.asked_for_session {
            self.asked_for_session = true;
            if let Some(request) = self.nas.connect() {
                self.tell(&rrc::information(&request));
            }
        }
    }

    /// Sends a control message.
    fn tell(&mut self, message: &[u8]) {
        let packet = self.control.bearer.wrap(message);
        self.control.link.send(&packet);
    }

    /// Sends what is planned for slot `n`.
    fn say<R: Radio>(&mut self, radio: &mut R, receiver: &mut Receiver, link: &Link<'_>, n: u64) -> Result<(), R::Error> {
        let plan = core::mem::take(&mut self.plans[n as usize % AHEAD]);
        let number = (n % 10) as usize;
        let answers = &plan.answers[..plan.count];
        if let Some((permission, span)) = plan.grant {
            let version = Redundancy::new(permission.version).unwrap_or(Redundancy::FIRST);
            let grant = Grant::new(permission.blocks, span, permission.rate, version);
            let Some(grant) = grant else { return Ok(()) };
            let before = radio.now().0;
            let i = self.fill(&permission, grant.bytes(), n);
            self.filling += (radio.now().0 - before) as u32;
            let symbols = span.start..span.start + span.symbols;
            let samples = start(symbols.start)..if symbols.end == 14 { SLOT } else { start(symbols.end) };
            let at = receiver.pace.slot(n, samples.start as i64 - self.advance);
            let tuning = receiver.pace.tuning();
            let sender = Sender { rnti: self.rnti, pci: link.region.pci(), dmrs_position: link.region.dmrs_position };
            let acks = Acks { answers, weight: self.settings.weight };
            let block = &self.sent[i].block[..grant.bytes()];
            let Receiver { encoder, recording, .. } = receiver;
            // The symbols follow each other without a gap.
            return radio.transmit_as_made(at, &mut recording.0, samples, &mut |slot, tell| {
                encoder.write(block, &grant, number, &sender, acks, &mut Modulator::new(slot, tuning).telling(tell))
            });
        }

        // Ask for permission if something waits and none is on the way.
        let waiting = self.waiting(n) > 0 && self.plans.iter().all(|p| p.grant.is_none());
        let request = if waiting { self.settings.request_at(n) } else { None };
        if link.access.turns.downlink_symbols(n) > 0 {
            return Ok(());
        }
        crate::phy::silence(&mut receiver.recording.0);
        let mut modulator = Modulator::new(&mut receiver.recording.0, receiver.pace.tuning());
        let place = if answers.is_empty() { None } else { self.settings.answer_at(plan.resource) };
        let overlap = place.zip(request).is_some_and(|(a, r)| {
            a.start < r.start + r.symbols && r.start < a.start + a.symbols
        });
        let mut used: Option<core::ops::Range<usize>> = None;
        let mut note = |r: core::ops::Range<usize>| {
            used = Some(used.take().map_or(r.clone(), |u| u.start.min(r.start)..u.end.max(r.end)));
        };
        if let Some(place) = place {
            note(place.write(number, Report { answers, request: overlap }, &mut modulator));
        }
        if let Some(place) = request.filter(|_| !overlap) {
            note(place.write(number, Report { answers: &[], request: true }, &mut modulator));
        }
        match used {
            Some(symbols) => self.send_symbols(radio, receiver, n, symbols),
            None => Ok(()),
        }
    }

    fn send_symbols<R: Radio>(
        &self,
        radio: &mut R,
        receiver: &Receiver,
        n: u64,
        symbols: core::ops::Range<usize>,
    ) -> Result<(), R::Error> {
        let samples = start(symbols.start)..if symbols.end == 14 { SLOT } else { start(symbols.end) };
        radio.transmit(receiver.pace.slot(n, samples.start as i64 - self.advance), &receiver.recording.0[samples])
    }

    fn waiting(&self, n: u64) -> usize {
        let data = self.data.as_ref().map_or(0, |d| d.link.waiting(n));
        self.control.link.waiting(n) + data
    }

    /// Makes the block that the cell gave permission for, or finds it if it was
    /// sent before. Returns its place.
    fn fill(&mut self, permission: &Permission, bytes: usize, n: u64) -> usize {
        let Permission { process, new_data, .. } = *permission;
        if let Some(i) = self.sent.iter().position(|s| s.process == process && s.new_data == new_data) {
            return i;
        }
        let same = self.sent.iter().position(|s| s.process == process);
        let i = same.unwrap_or(self.last_sent % KEPT);
        self.last_sent = i + 1;
        let left = (self.waiting(n), self.settings.data.map_or(0, |d| d.group));
        let sent = &mut self.sent[i];
        (sent.process, sent.new_data) = (process, new_data);
        let mut block = Builder::new(&mut sent.block[..bytes]);
        let mut part = Packet::new();
        while self.control.link.next(n, block.room(), &mut part) {
            block.message(CONTROL, &part);
        }
        if let (Some(pipe), Some(d)) = (&mut self.data, self.settings.data) {
            while pipe.link.next(n, block.room(), &mut part) {
                block.message(d.channel, &part);
            }
            let rest = pipe.link.waiting(n);
            if rest > 0 {
                block.waiting(left.1, rest);
            }
        }
        let rest = self.control.link.waiting(n);
        if rest > 0 {
            block.waiting(0, rest);
        }
        block.finish();
        i
    }
}
