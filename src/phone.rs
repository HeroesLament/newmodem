//! The way in: a phone from switching on to sending packets.
//!
//! Each stage is a type of its own, so that only what makes sense can be
//! asked for. A [`Phone`] has a radio and knows where to look. [`camp`] finds
//! the cell there and gives [`Camped`]. [`connect`] calls it and gives
//! [`Connected`], which has to be run slot by slot and takes packets once the
//! network has given out an address.
//!
//! ```no_run
//! use nrwave::phone::{Carrier, Memory, Phone};
//! use nrwave::radio::Radio;
//! use nrwave::stack::nas::Sim;
//! use nrwave::ue::session::Event;
//!
//! fn run<R: Radio>(radio: R, sim: Sim, packet: &[u8]) -> Result<(), nrwave::phone::Error<R::Error>> {
//!     // Large: meant for a `static`, or the heap of a host.
//!     let mut memory = Box::new(Memory::new());
//!     let carrier = Carrier { centre_hz: 2_489_000_000, ssb_offset: -10 };
//!     let mut phone = Phone::new(radio, &mut memory, carrier);
//!     let camped = phone.camp()?;
//!     let mut connected = camped.connect(sim, 0x1234_5678)?;
//!     loop {
//!         connected.slot(&mut |event| if let Event::Packet(p) = event { /* for the host */ })?;
//!         if connected.address().is_some() {
//!             connected.send(packet);
//!         }
//!     }
//! }
//! ```
//!
//! [`camp`]: Phone::camp
//! [`connect`]: Camped::connect

use core::fmt;

use crate::phy::grid::RECORDING;
use crate::phy::pdcch::Region;
use crate::phy::search::{Cell, Search};
use crate::phy::{Spacing, Waveform, MAX_BLOCKS, SLOT};
use crate::radio::{Radio, Sample, SampleTime};
use crate::stack::access::Access;
use crate::stack::nas::{Sim, State};
use crate::stack::schema::Tag;
use crate::stack::sib1::Sib1;
use crate::ue::session::{Event, Session};
use crate::ue::{Link, Outcome, Receiver};

/// Where to look for a cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Carrier {
    /// Centre of the channel, to which the radio is tuned.
    pub centre_hz: u32,
    /// Subcarriers from there to the centre of the synchronisation block.
    pub ssb_offset: i16,
}

/// All memory a phone needs (about 180 KB). Nothing else is allocated.
pub struct Memory {
    receiver: Receiver,
    search: Search,
    /// What the search has been prepared for.
    prepared: Option<i16>,
    session: Option<Session>,
}

impl Memory {
    /// Memory with nothing in it.
    pub const fn new() -> Self {
        Self { receiver: Receiver::new(), search: Search::empty(), prepared: None, session: None }
    }
}

impl Default for Memory {
    fn default() -> Self {
        Self::new()
    }
}

/// Why it did not go on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    /// The radio failed.
    Radio(E),
    /// No cell was found.
    NoCell,
    /// The cell takes nobody (`cellBarred`).
    Barred,
    /// There is a cell, and SIB1 never came through.
    NoSib1,
    /// The cell does something this phone does not know.
    Unsupported(Unsupported),
    /// The cell did not answer the preamble.
    NoAnswer,
    /// The cell answered the preamble, and not what came after it.
    NotHeard,
    /// The cell has no room.
    Rejected,
}

/// What this phone does not know.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unsupported {
    /// Where the cell keeps its first control region.
    Region,
    /// How the cell wants to be called.
    Access,
    /// This in the settings for the connection.
    Setting(Tag),
    /// The settings could not be read.
    Settings,
    /// The width of the channel: the build has no room for it, or the radio
    /// cannot run at its rate.
    Bandwidth,
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Self::Radio(e)
    }
}

impl<E: fmt::Display> fmt::Display for Error<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Radio(e) => write!(f, "radio: {e}"),
            Self::NoCell => f.write_str("no cell"),
            Self::Barred => f.write_str("the cell takes nobody"),
            Self::NoSib1 => f.write_str("a cell, but its SIB1 did not come through"),
            Self::Unsupported(what) => write!(f, "the cell does something not supported: {what:?}"),
            Self::NoAnswer => f.write_str("the cell did not answer"),
            Self::NotHeard => f.write_str("the cell answered and then did not hear the request"),
            Self::Rejected => f.write_str("the cell has no room"),
        }
    }
}

impl<E: fmt::Debug + fmt::Display> core::error::Error for Error<E> {}

/// A phone that is not in a cell.
pub struct Phone<'m, R> {
    radio: R,
    memory: &'m mut Memory,
    carrier: Carrier,
}

impl<'m, R: Radio> Phone<'m, R> {
    /// A phone with this `radio`, which is tuned to the centre of `carrier`.
    pub fn new(radio: R, memory: &'m mut Memory, carrier: Carrier) -> Self {
        Self { radio, memory, carrier }
    }

    /// The radio, to tune it for example.
    pub fn radio(&mut self) -> &mut R {
        &mut self.radio
    }

    /// Gives the radio back.
    pub fn into_radio(self) -> R {
        self.radio
    }

    /// Finds the cell, settles on its frequency and reads whose it is and how
    /// to get in.
    ///
    /// # Errors
    /// Says how far it came. It can be tried again.
    #[inline(never)]
    pub fn camp(&mut self) -> Result<Camped<'_, R>, Error<R::Error>> {
        let Carrier { centre_hz, ssb_offset } = self.carrier;
        let Memory { receiver, search, prepared, session } = &mut *self.memory;
        // The search works at the narrow rate, which any radio has. A block
        // outside that channel is looked for with the radio moved onto it.
        receiver.change_wave(&mut self.radio, Waveform::NARROW)?;
        let reach = (Waveform::NARROW.width() / 2 - crate::phy::ssb::WIDTH / 2) as u16;
        let looked_at = if ssb_offset.unsigned_abs() <= reach {
            ssb_offset
        } else if self.radio.shift(ssb_offset as i32 * crate::phy::SUBCARRIER_HZ as i32)? {
            0
        } else {
            return Err(Error::Unsupported(Unsupported::Region));
        };
        if *prepared != Some(looked_at) {
            search.prepare(looked_at);
            *prepared = Some(looked_at);
        }
        let found = find(&mut self.radio, receiver, search);
        self.radio.shift(0)?;
        let (at, cell) = found?.ok_or(Error::NoCell)?;
        if cell.broadcast.mib.barred {
            return Err(Error::Barred);
        }
        // SIB1 comes in the first control region and below it. If that does
        // not fit in the narrow channel, it is read in the widest one.
        let region = match Region::new(&cell, ssb_offset) {
            Some(region) => region,
            None => {
                let wide = Waveform::new(Spacing::Khz15, MAX_BLOCKS).ok_or(Error::Unsupported(Unsupported::Region))?;
                Region::in_wave(&cell, ssb_offset, wide).ok_or(Error::Unsupported(Unsupported::Region))?
            }
        };
        let message = receiver.sib1(&mut self.radio, at, &cell, &region, centre_hz)?.ok_or(Error::NoSib1)?;
        let sib1 = Sib1::parse(message.bytes()).map_err(|_| Error::NoSib1)?;
        // From here on the phone works in the whole channel.
        let region = match &sib1.access {
            Some(access) if access.blocks != region.wave.blocks() => {
                let unsupported = Error::Unsupported(Unsupported::Bandwidth);
                let wave = Waveform::new(Spacing::Khz15, access.blocks).ok_or(unsupported)?;
                if !receiver.change_wave(&mut self.radio, wave)? {
                    return Err(Error::Unsupported(Unsupported::Bandwidth));
                }
                Region::in_wave(&cell, ssb_offset, wave).ok_or(Error::Unsupported(Unsupported::Region))?
            }
            _ => region,
        };
        Ok(Camped {
            radio: &mut self.radio,
            receiver,
            search,
            carrier: self.carrier,
            session,
            cell,
            region,
            sib1,
            next: None,
        })
    }
}

/// Times the cell to move to is looked for.
const MOVE_TRIES: usize = 8;

/// Offsets at which a cell is looked for, if the radio can be tuned: crystals
/// are off by up to 10 parts in a million, and the search takes 5 kHz.
const OFFSETS_HZ: [i32; 7] = [0, -8_000, 8_000, -16_000, 16_000, -24_000, 24_000];
/// Times a cell is looked for where it is likely to be.
const TRIES: usize = 6;
/// The radio is tuned again if the cell is further off than this.
const FAR_HZ: i32 = 700;

/// Finds a cell and tunes to it.
fn find<R: Radio>(
    radio: &mut R,
    receiver: &mut Receiver,
    search: &mut Search,
) -> Result<Option<(SampleTime, Cell)>, R::Error> {
    // Where it was the last time comes first. Something else on the air may
    // cover the cell for a while, so it is looked for more than once anywhere.
    let tries = if radio.tune(radio.offset_hz())? { 1 } else { TRIES };
    if let Some(found) = receiver.find(radio, search, tries)? {
        return follow(radio, receiver, search, found);
    }
    for offset in OFFSETS_HZ.into_iter().chain(OFFSETS_HZ) {
        if !radio.tune(offset)? {
            break;
        }
        if let Some(found) = receiver.find(radio, search, 1)? {
            return follow(radio, receiver, search, found);
        }
    }
    Ok(None)
}

/// Tunes to a cell that was found, if it is far off, and finds it there.
fn follow<R: Radio>(
    radio: &mut R,
    receiver: &mut Receiver,
    search: &mut Search,
    found: (SampleTime, Cell),
) -> Result<Option<(SampleTime, Cell)>, R::Error> {
    let miss = found.1.frequency_offset_hz;
    if miss.abs() > FAR_HZ && radio.tune(radio.offset_hz() + miss)? {
        return receiver.find(radio, search, TRIES);
    }
    Ok(Some(found))
}

/// A phone that listens to a cell.
pub struct Camped<'p, R> {
    radio: &'p mut R,
    receiver: &'p mut Receiver,
    search: &'p mut Search,
    carrier: Carrier,
    session: &'p mut Option<Session>,
    cell: Cell,
    region: Region,
    sib1: Sib1,
    /// The slot to go on with.
    next: Option<u64>,
}

impl<'p, R: Radio> Camped<'p, R> {
    /// The cell as it was found, with its frequency settled.
    pub fn cell(&self) -> &Cell {
        &self.cell
    }

    /// Whose cell it is.
    pub fn sib1(&self) -> &Sib1 {
        &self.sib1
    }

    /// The slot in which SIB1 came.
    pub fn recording(&self) -> &[Sample; RECORDING] {
        self.receiver.recording()
    }

    /// The radio.
    pub fn radio(&mut self) -> &mut R {
        self.radio
    }

    /// Lets one slot (1 ms) pass: stays on the cell, and follows its time and
    /// frequency. Returns whether system information came in it.
    ///
    /// # Errors
    /// Passes on errors of the radio, and needs to know how the cell divides
    /// its time.
    pub fn slot(&mut self) -> Result<bool, Error<R::Error>> {
        let access = self.sib1.access.as_ref().ok_or(Error::Unsupported(Unsupported::Access))?;
        let link = Link { region: &self.region, access };
        let n = *self.next.get_or_insert_with(|| Session::first_slot(self.receiver, self.radio));
        let heard = self.receiver.idle(self.radio, &link, n)?;
        self.next = Some(n + 1);
        Ok(heard.is_some())
    }

    /// Calls the cell and asks for a connection. From there on the phone
    /// registers with the network as `sim` by itself. `identity` is any number
    /// that other phones are not likely to choose.
    ///
    /// # Errors
    /// Says how far it came.
    #[inline(never)]
    pub fn connect(self, sim: Sim, identity: u64) -> Result<Connected<'p, R>, Error<R::Error>> {
        let Self { radio, receiver, search, carrier, session, cell, region, sib1, .. } = self;
        let access = sib1.access.ok_or(Error::Unsupported(Unsupported::Access))?;
        let outcome = receiver.connect(radio, &region, &access, identity)?;
        let (address, advance, transaction, settings) = match outcome {
            Outcome::Connected { address, advance, transaction, settings } => (address, advance, transaction, settings),
            Outcome::NoAnswer | Outcome::Arrived { .. } => return Err(Error::NoAnswer),
            Outcome::NotHeard { .. } => return Err(Error::NotHeard),
            Outcome::Rejected => return Err(Error::Rejected),
        };
        let link = Link { region: &region, access: &access };
        let new = Session::new(&link, address, advance, transaction, settings.bytes(), sim)
            .map_err(|what| Error::Unsupported(what.map_or(Unsupported::Settings, Unsupported::Setting)))?;
        let next = Session::first_slot(receiver, radio);
        Ok(Connected { radio, receiver, search, carrier, session: session.insert(new), cell, region, access, next })
    }
}

/// A phone with a connection.
pub struct Connected<'p, R> {
    radio: &'p mut R,
    receiver: &'p mut Receiver,
    search: &'p mut Search,
    carrier: Carrier,
    session: &'p mut Session,
    cell: Cell,
    region: Region,
    access: Access,
    next: u64,
}

impl<R: Radio> Connected<'_, R> {
    /// The cell as it was found.
    pub fn cell(&self) -> &Cell {
        &self.cell
    }

    /// Lets one slot (1 ms) pass: hears the cell, answers it, and tells
    /// `happened` what that brought. Has to be called again before the next
    /// slots are over.
    ///
    /// # Errors
    /// Passes on errors of the radio, and stops at what the cell asks for and
    /// this phone does not know.
    pub fn slot(&mut self, happened: &mut dyn FnMut(Event)) -> Result<(), Error<R::Error>> {
        let link = Link { region: &self.region, access: &self.access };
        self.session.slot(self.radio, self.receiver, &link, self.next, happened)?;
        self.next += 1;
        if let Some(to) = self.session.moving() {
            self.move_to(to.pci, to.address, happened)?;
        }
        match self.session.unsupported() {
            Some(tag) => Err(Error::Unsupported(Unsupported::Setting(tag))),
            None => Ok(()),
        }
    }

    /// Where the time went, for finding out.
    #[doc(hidden)]
    pub fn spent(&self) -> [(u32, [u32; 7]); 3] {
        self.session.spent
    }

    /// Goes to the cell `pci` on the same channel, where the phone is known as
    /// `address`. The session has everything ready for it.
    ///
    /// # Errors
    /// Passes on errors of the radio, and says so if the cell is not there or
    /// does not answer. The connection is lost then.
    fn move_to(&mut self, pci: u16, address: u16, happened: &mut dyn FnMut(Event)) -> Result<(), Error<R::Error>> {
        // The cell may be weaker than the one the phone comes from for a
        // while, which the search then finds instead.
        let mut found = None;
        let mut offset_hz = 0;
        for _ in 0..MOVE_TRIES {
            let Some((at, cell)) =
                self.receiver.find(self.radio, self.search, 1)?.filter(|(_, cell)| cell.pci.get() == pci)
            else {
                continue;
            };
            // Its crystal is another one: the radio goes where the cell is, as
            // for a cell that is found from nothing, and looks again there.
            let miss = cell.frequency_offset_hz;
            if miss.abs() > FAR_HZ && self.radio.tune(self.radio.offset_hz() + miss)? {
                offset_hz += miss;
                continue;
            }
            offset_hz += miss;
            found = Some((at, cell));
            break;
        }
        let (at, cell) = found.ok_or(Error::NoCell)?;
        let region = Region::new(&cell, self.carrier.ssb_offset).ok_or(Error::Unsupported(Unsupported::Region))?;
        self.receiver.follow(at, &cell);
        // The cell is taken to be set up like the one before, except for who
        // it is: it does say how in its order, which is not read yet.
        let random = at.0 ^ (address as u64) << 20;
        let advance =
            self.receiver.arrive(self.radio, &region, &self.access, random, address)?.ok_or(Error::NoAnswer)?;
        (self.cell, self.region) = (cell, region);
        let link = Link { region: &self.region, access: &self.access };
        self.session.arrived(&link, advance);
        self.next = Session::first_slot(self.receiver, self.radio);
        happened(Event::Moved { offset_hz, advance });
        Ok(())
    }

    /// Sends a packet to the internet. False if there is no address yet, or
    /// too much is waiting already.
    pub fn send(&mut self, packet: &[u8]) -> bool {
        self.session.send(packet)
    }

    /// How far the phone is with the network.
    pub fn state(&self) -> State {
        self.session.state()
    }

    /// The address that the cell knows the phone by (C-RNTI).
    pub fn cell_address(&self) -> u16 {
        self.session.address()
    }

    /// The address the network gave the phone, once it has.
    pub fn address(&self) -> Option<[u8; 4]> {
        match self.state() {
            State::Online(address) => Some(address),
            _ => None,
        }
    }

    /// The radio.
    pub fn radio(&mut self) -> &mut R {
        self.radio
    }

    /// Stays for so many slots more without sending anything new, so that what
    /// is on its way can leave.
    ///
    /// # Errors
    /// Passes on errors of the radio.
    pub fn linger(self, slots: u64) -> Result<(), Error<R::Error>> {
        let later = self.radio.now() + slots * SLOT as u64;
        Ok(self.radio.receive(later, &mut [Sample::ZERO; 1])?)
    }
}
