//! Radio resource control, TS 38.331: the messages that set up a connection
//! and change it, and the settings in them.

use super::bits::{Malformed, Reader, Writer};
use super::packet::Packet;
use super::schema::{self, Tag, Value};
use crate::phy::pucch::Place;
use crate::phy::Pci;

/// Asks for a connection to register with the network. `identity`, of which 39
/// bits count, is any number that other phones are not likely to choose.
pub fn setup_request(identity: u64) -> [u8; 6] {
    // A message of the first kind, and of those the first; a random identity.
    let start = 0b0001;
    /// Why: the phone itself has something to tell the network.
    const SIGNALLING: u64 = 3;
    let message = start << 44 | (identity & ((1 << 39) - 1)) << 5 | SIGNALLING << 1;
    let [_, _, bytes @ ..] = message.to_be_bytes();
    bytes
}

/// What a cell says to a phone that asked for a connection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reply {
    /// Not now.
    Reject,
    /// Here are your settings. The number has to be in the answer.
    Setup(u8),
}

impl Reply {
    /// Reads the start of the message. `None` if it is something else.
    pub fn parse(message: &[u8]) -> Option<Self> {
        match message.first()? >> 5 {
            0 => Some(Self::Reject),
            1 => Some(Self::Setup(message[0] >> 3 & 3)),
            _ => None,
        }
    }
}

/// Places on the uplink control channel of one phone.
const PLACES: usize = 8;

/// When and where a phone may ask for permission to send.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Every so many slots,
    pub period: u16,
    /// in this one of them,
    pub offset: u16,
    /// at the place with this number.
    pub place: u8,
}

/// How data travels.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Data {
    /// Number of the bearer.
    pub bearer: u8,
    /// Logical channel.
    pub channel: u8,
    /// Its group in reports of what is waiting.
    pub group: u8,
    /// Bits of the numbers on the radio link.
    pub link_width: u32,
    /// Bits of the numbers of packets.
    pub packet_width: u32,
    /// Whether packets have a header with their class, up and down.
    pub class: (bool, bool),
}

/// An order to go to another cell (handover).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Move {
    /// Identity of the cell to go to.
    pub pci: u16,
    /// Address of the phone there (C-RNTI).
    pub address: u16,
    /// Channel number of its synchronisation block, which goes into the keys.
    pub block: u32,
    /// Which link of the chain of keys the new ones hang on, if they change.
    pub hop: Option<u8>,
}

/// What a cell has told one phone.
#[derive(Clone, Debug)]
pub struct Settings {
    id: u16,
    /// An order to move that came with the settings, until it is taken.
    moved: Option<Move>,
    /// When to ask for permission to send.
    pub request: Option<Request>,
    places: [Option<Place>; PLACES],
    /// Numbers of the places for one or two answers.
    answers: [u8; PLACES],
    answer_count: usize,
    /// Weight of answers inside uplink data.
    pub weight: u8,
    /// The bearer for data, once there is one.
    pub data: Option<Data>,
    /// Asks for something this phone does not know.
    pub unsupported: Option<Tag>,
    /// What to measure and when to report a better neighbour (event A3).
    pub a3: Option<A3>,
    /// Resource blocks of the phone's own control region, from the edge of
    /// the channel.
    pub region_blocks: usize,
}

/// Report a neighbour when it is better than the serving cell by `offset`
/// (plus `hysteresis`) for `time_ms` (TS 38.331 event A3, on SS-RSRP).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct A3 {
    /// The number to put in the report.
    pub meas_id: u8,
    /// In half decibels, -30 to 30.
    pub offset: i8,
    /// In half decibels, 0 to 30.
    pub hysteresis: u8,
    /// Time to trigger.
    pub time_ms: u16,
}

/// Time to trigger, by its number in the message.
const TRIGGER_MS: [u16; 16] = [0, 40, 64, 80, 100, 128, 160, 256, 320, 480, 512, 640, 1024, 1280, 2560, 5120];

impl Settings {
    /// Nothing told yet, by cell `pci`.
    pub fn new(pci: Pci) -> Self {
        Self {
            id: pci.get(),
            moved: None,
            request: None,
            places: [None; PLACES],
            answers: [0; PLACES],
            answer_count: 0,
            weight: 0,
            data: None,
            unsupported: None,
            a3: None,
            region_blocks: crate::phy::pdcch::REGION_BLOCKS,
        }
    }

    /// Where to ask for permission to send, in slot `n`.
    pub fn request_at(&self, n: u64) -> Option<Place> {
        let r = self.request.filter(|r| n % r.period as u64 == r.offset as u64)?;
        *self.places.get(r.place as usize)?
    }

    /// Where to answer, at the resource with this number.
    pub fn answer_at(&self, resource: usize) -> Option<Place> {
        let number = *self.answers[..self.answer_count].get(resource)?;
        *self.places.get(number as usize)?
    }

    /// Takes over the settings in the first message of a connection.
    ///
    /// # Errors
    /// Fails if the message is broken.
    pub fn start(&mut self, message: &[u8]) -> Result<(), Malformed> {
        let mut group = None;
        schema::read(&mut Reader::new(message), schema::FIRST_MESSAGE, &mut |tag, v| {
            if let (Tag::CellGroup, Value::Bytes(r, _)) = (tag, v) {
                group = Some(r);
            }
        })?;
        self.update(group.ok_or(Malformed)?)
    }

    /// Takes over the settings for this group of cells.
    fn update(&mut self, mut r: Reader<'_>) -> Result<(), Malformed> {
        const PERIODS: [u16; 15] = [0, 0, 1, 2, 4, 5, 8, 10, 16, 20, 40, 80, 160, 320, 640];
        let mut place = Place { blocks: [0; 2], start: 0, symbols: 1, shift: 0, id: self.id };
        let (mut number, mut set, mut period) = (0, 0, (0, 0));
        let mut channel = Data::default();
        let mut for_data = false;
        schema::read(&mut r, schema::CELL_GROUP, &mut |tag, value| {
            let v = value.number();
            let mut check = |good: bool| {
                if !good {
                    self.unsupported.get_or_insert(tag);
                }
            };
            match tag {
                // The settings that follow are for the cell to go to.
                Tag::Sync => self.moved = Some(Move { pci: self.id, address: 0, block: 0, hop: None }),
                Tag::SyncCell => {
                    (self.id, place.id) = (v as u16, v as u16);
                    if let Some(m) = &mut self.moved {
                        m.pci = v as u16;
                    }
                }
                Tag::SyncAddress => {
                    if let Some(m) = &mut self.moved {
                        m.address = v as u16;
                    }
                }
                Tag::SyncBlock => {
                    if let Some(m) = &mut self.moved {
                        m.block = v as u32;
                    }
                }
                // A preamble of its own: the cell is called like any other.
                Tag::SyncPreamble => check(false),
                Tag::RequestPeriod => period = (PERIODS[(v >> 32) as usize % 15], v as u16),
                Tag::RequestResource => {
                    check(period.0 > 0);
                    self.request = Some(Request { period: period.0.max(1), offset: period.1, place: v as u8 });
                }
                Tag::AnswerSet => {
                    set = v;
                    if set == 0 {
                        self.answer_count = 0;
                    }
                }
                Tag::AnswerSetMember if set == 0 => {
                    check(self.answer_count < PLACES);
                    if self.answer_count < PLACES {
                        self.answers[self.answer_count] = v as u8;
                        self.answer_count += 1;
                    }
                }
                Tag::Answer => number = v as usize,
                Tag::AnswerBlock => place.blocks = [v as usize; 2],
                Tag::AnswerSecondBlock => place.blocks[1] = v as usize,
                Tag::AnswerShift => place.shift = v as u8,
                Tag::AnswerSymbols => place.symbols = v as usize + 1,
                Tag::AnswerStart => {
                    place.start = v as usize;
                    check(number < PLACES);
                    if let Some(p) = self.places.get_mut(number) {
                        *p = Some(place);
                    }
                }
                // Groups of six blocks from the lowest, in two symbols.
                Tag::RegionBlocks => {
                    let groups = (v << 19).leading_ones() as usize;
                    let lowest = groups > 0 && v == ((1u64 << groups) - 1) << (45 - groups);
                    check(lowest);
                    if lowest {
                        self.region_blocks = 6 * groups;
                    }
                }
                Tag::RegionSymbols => check(v == 1),
                Tag::RegionInterleaved | Tag::RegionId => check(false),
                // Two places for messages of four elements, or one for eight.
                Tag::SpaceFour => check(v <= 2),
                Tag::SpaceEight => check(v <= 1),
                Tag::SpaceOther | Tag::SpaceFormats => check(v == 0),
                Tag::UpPrecoded => check(v == 1),
                Tag::AckWeight => self.weight = v as u8,
                Tag::Channel => (channel.channel, for_data) = (v as u8 + 1, false),
                Tag::ForData => for_data = true,
                Tag::Unacknowledged => check(!for_data),
                Tag::AmLengthUp => channel.link_width = if v == 0 { 12 } else { 18 },
                Tag::AmLengthDown => check(channel.link_width == if v == 0 { 12 } else { 18 }),
                Tag::ChannelGroup if for_data => {
                    channel.group = v as u8;
                    let old = self.data.unwrap_or_default();
                    self.data =
                        Some(Data { bearer: old.bearer, packet_width: old.packet_width, class: old.class, ..channel });
                }
                _ => {}
            }
        })
    }
}

/// What the cell wants from a phone with a connection.
#[derive(Clone, Debug)]
#[allow(clippy::large_enum_variant)]
pub enum Command {
    /// Sign, and encrypt, from now on, with the algorithms of these numbers.
    Secure {
        /// Number for the answer.
        transaction: u8,
        /// Of the encryption, 0 for none.
        cipher: u8,
        /// Of the signature.
        integrity: u8,
    },
    /// Tell what the phone can do.
    Enquiry(u8),
    /// The settings have changed. May hold a message from the network, and an
    /// order to go to another cell, which the settings are for then.
    Reconfigured(u8, Option<Packet>, Option<Move>),
    /// A message from the network.
    Information(Packet),
    /// The connection is over.
    Release,
    /// Something else.
    Other,
}

impl Command {
    /// Reads the message, and takes over new settings.
    ///
    /// # Errors
    /// Fails if the message is broken.
    pub fn parse(message: &[u8], settings: &mut Settings) -> Result<Self, Malformed> {
        let (mut kind, mut transaction) = (None, 0);
        let (mut cipher, mut integrity) = (0, 0);
        let mut inner = None;
        let mut group = None;
        let mut data = None;
        let mut hop = None;
        // Report settings with event A3, by their number, and the number of
        // the setting being read; then the measurement that uses it.
        let mut a3: Option<(u8, A3)> = None;
        let (mut report, mut meas_id) = (0u8, 0u8);
        schema::read(&mut Reader::new(message), schema::MESSAGE, &mut |tag, value| {
            let v = value.number();
            let low = v as u32;
            match (tag, value) {
                (Tag::ReportConfig, _) => report = low as u8 + 1,
                (Tag::EventA3, _) => a3 = Some((report, A3 { meas_id: 0, offset: 0, hysteresis: 0, time_ms: 0 })),
                (Tag::A3Offset, _) => _ = a3.as_mut().map(|(_, e)| e.offset = low as i8 - 30),
                (Tag::A3Hysteresis, _) => _ = a3.as_mut().map(|(_, e)| e.hysteresis = low as u8),
                (Tag::A3Time, _) => _ = a3.as_mut().map(|(_, e)| e.time_ms = TRIGGER_MS[low as usize % 16]),
                (Tag::MeasId, _) => meas_id = low as u8 + 1,
                (Tag::MeasIdReport, _) => {
                    if let Some((r, e)) = a3.as_mut().filter(|(r, _)| *r == low as u8 + 1) {
                        let _ = r;
                        e.meas_id = meas_id;
                    }
                }
                (Tag::Reconfiguration | Tag::Release | Tag::Security | Tag::Information | Tag::Enquiry, _) => {
                    kind = Some(tag)
                }
                (Tag::Transaction, _) => transaction = v as u8,
                (Tag::Ciphering, _) => cipher = v as u8,
                (Tag::Integrity, _) => integrity = v as u8,
                (Tag::KeyHop, _) => hop = Some(v as u8),
                // Keys from a new start with the network.
                (Tag::KeyChange, _) if v == 1 => _ = settings.unsupported.get_or_insert(tag),
                (Tag::FullAgain, _) => _ = settings.unsupported.get_or_insert(tag),
                (Tag::Nas, Value::Bytes(mut r, length)) => {
                    let mut p = Packet::new();
                    (0..length).for_each(|_| p.add(&[r.number(8).unwrap_or(0) as u8]));
                    inner = Some(p);
                }
                (Tag::CellGroup, Value::Bytes(r, _)) => group = Some(r),
                // Comes after the header marks.
                (Tag::SdapDown, _) => data.get_or_insert(Data::default()).class.1 = v == 0,
                (Tag::SdapUp, _) => data.get_or_insert(Data::default()).class.0 = v == 0,
                (Tag::DataBearer, _) => data.get_or_insert(Data::default()).bearer = v as u8 + 1,
                (Tag::PdcpUp, _) => data.get_or_insert(Data::default()).packet_width = if v == 0 { 12 } else { 18 },
                (Tag::PdcpDown, _) => {
                    let width = if v == 0 { 12 } else { 18 };
                    if data.is_some_and(|d| d.packet_width != width) {
                        settings.unsupported.get_or_insert(tag);
                    }
                }
                (Tag::DataIntegrity, _) => _ = settings.unsupported.get_or_insert(tag),
                _ => {}
            }
        })?;
        if let Some((_, e)) = a3.filter(|(_, e)| e.meas_id != 0) {
            settings.a3 = Some(e);
        }
        if let Some(d) = data {
            let old = settings.data.unwrap_or_default();
            settings.data = Some(Data { channel: old.channel, group: old.group, link_width: old.link_width, ..d });
        }
        if let Some(group) = group {
            settings.update(group)?;
        }
        Ok(match kind {
            Some(Tag::Security) => Self::Secure { transaction, cipher, integrity },
            Some(Tag::Enquiry) => Self::Enquiry(transaction),
            Some(Tag::Reconfiguration) => {
                let moved = settings.moved.take().map(|m| Move { hop, ..m });
                Self::Reconfigured(transaction, inner, moved)
            }
            Some(Tag::Information) => inner.map_or(Self::Other, Self::Information),
            Some(Tag::Release) => Self::Release,
            _ => Self::Other,
        })
    }
}

/// Kinds of messages from a phone with a connection.
const MEASURED: u64 = 0;
const RECONFIGURED: u64 = 1;
const SET_UP: u64 = 2;
const SECURED: u64 = 5;
const INFORMATION: u64 = 7;
const CAPABILITIES: u64 = 9;

/// Answers [`Reply::Setup`], with a first `message` to the network.
pub fn setup_complete(transaction: u8, message: &[u8]) -> Packet {
    // The first network of the cell; none of the six parts that may
    // be there.
    Writer::default()
        .number(SET_UP, 5)
        .number(transaction as u64, 2)
        .number(0, 1)
        .number(0, 6)
        .number(0, 4)
        .bytes(message)
        .finish()
}

/// Answers [`Command::Secure`].
pub fn secured(transaction: u8) -> Packet {
    Writer::default().number(SECURED, 5).number(transaction as u64, 2).number(0, 3).finish()
}

/// Answers [`Command::Reconfigured`].
pub fn reconfigured(transaction: u8) -> Packet {
    Writer::default().number(RECONFIGURED, 5).number(transaction as u64, 2).number(0, 3).finish()
}

/// Carries a `message` to the network.
pub fn information(message: &[u8]) -> Packet {
    Writer::default().number(INFORMATION, 5).number(0, 1).number(0b100, 3).bytes(message).finish()
}

/// A cell as measured: its identity and SS-RSRP on the report's scale
/// (TS 38.133: 0 is below -156 dBm, then one step a decibel up to 127).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Measured {
    /// Identity of the cell.
    pub pci: u16,
    /// 0 to 127.
    pub rsrp: u8,
}

/// Reports measurement `meas_id`: the serving cell and up to eight
/// neighbours, best first (TS 38.331 MeasurementReport).
pub fn measurement_report(meas_id: u8, serving: Measured, neighbours: &[Measured]) -> Packet {
    // One cell: its identity, then results for the cell as a whole, from the
    // synchronization blocks, of which only RSRP.
    fn cell(w: &mut Writer, c: Measured) {
        w.number(0, 1).number(1, 1).number(u64::from(c.pci), 10);
        w.number(0, 1).number(0b10, 2).number(0b100, 3).number(u64::from(c.rsrp.min(127)), 7);
    }
    let neighbours = &neighbours[..neighbours.len().min(8)];
    let mut w = Writer::default();
    // The message, its only form, and nothing after the results.
    w.number(MEASURED, 5).number(0, 1).number(0, 2);
    // Results: no extensions, neighbours or not, which measurement.
    w.number(0, 1).number(u64::from(!neighbours.is_empty()), 1).number(u64::from(meas_id.max(1) - 1), 6);
    // One serving cell, with no best neighbour named in it.
    w.number(0, 5).number(0, 1).number(0, 1).number(0, 5);
    cell(&mut w, serving);
    if !neighbours.is_empty() {
        w.number(0, 1).number(neighbours.len() as u64 - 1, 3);
        for &n in neighbours {
            cell(&mut w, n);
        }
    }
    w.finish()
}

/// Answers [`Command::Enquiry`]: a phone of release 15 for band 53 that can do
/// nothing beyond what it must.
pub fn capabilities(transaction: u8) -> Packet {
    const PHONE: [u8; 10] = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0x68];
    let mut w = Writer::default();
    w.number(CAPABILITIES, 5).number(transaction as u64, 2).number(0, 1);
    // One container, for this kind of radio.
    w.number(0b100, 3).number(1, 4).number(0, 3).bytes(&PHONE).finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn request_is_the_one_a_reference_encoder_makes() {
        assert_eq!(setup_request(0x12_3456_789a), [0x12, 0x46, 0x8a, 0xcf, 0x13, 0x46]);
        let hex = |p: Packet| format!("{p:?}");
        assert_eq!(hex(setup_complete(1, &[0xaa, 0xbb])), "120000aaaec0");
        assert_eq!(hex(secured(1)), "2a00");
        assert_eq!(hex(reconfigured(1)), "0a00");
        assert_eq!(hex(information(&[0xaa, 0xbb])), "3a01555d80");
        assert!(hex(capabilities(1)).starts_with("4a82028000"));
    }

    fn bytes(hex: &str) -> Vec<u8> {
        (0..hex.len() / 2).map(|i| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap()).collect()
    }

    #[test]
    fn commands_are_read() {
        let mut settings = Settings::new(Pci::new(1).unwrap());
        let c = Command::parse(&bytes("220910"), &mut settings);
        assert!(matches!(c, Ok(Command::Secure { transaction: 1, cipher: 2, integrity: 2 })), "{c:?}");
        let c = Command::parse(&bytes("2a80555760"), &mut settings);
        assert!(matches!(&c, Ok(Command::Information(p)) if p[..] == [0xaa, 0xbb]), "{c:?}");
    }

    /// From a live OCUDU cell.
    #[test]
    fn settings_are_read() {
        let mut s = Settings::new(Pci::new(1).unwrap());
        s.start(&bytes(include_str!("../../tests/data/rrc_setup.hex").trim())).unwrap();
        assert_eq!(s.unsupported, None);
        assert_eq!(s.request, Some(Request { period: 20, offset: 7, place: 1 }));
        let place = |start| Some(Place { blocks: [3; 2], start, symbols: 2, shift: 0, id: 1 });
        assert_eq!((s.request_at(27), s.request_at(28)), (place(2), None));
        assert_eq!((s.answer_at(0), s.answer_at(1), s.answer_at(2)), (place(0), place(2), None));
        assert_eq!((s.weight, s.data), (11, None));
    }

    #[test]
    fn an_order_to_move_is_read() {
        // What OCUDU's gNB 412 had gNB 411 tell a phone, 2026-12-19.
        let message = bytes(include_str!("../../tests/data/handover.hex").trim());
        let mut s = Settings::new(Pci::new(1).unwrap());
        let Ok(Command::Reconfigured(0, None, Some(to))) = Command::parse(&message, &mut s) else { panic!("not read") };
        assert_eq!(to, Move { pci: 2, address: 0x4602, block: 497_770, hop: Some(2) });
        assert_eq!(s.unsupported, None);
        // Answers are scrambled for the new cell.
        assert_eq!(s.answer_at(0).map(|p| p.id), Some(2));
    }

    #[test]
    fn a3_settings_in_an_order_to_move() {
        let message = bytes(include_str!("../../tests/data/handover.hex").trim());
        let mut s = Settings::new(Pci::new(1).unwrap());
        Command::parse(&message, &mut s).unwrap();
        assert_eq!(s.a3, Some(A3 { meas_id: 2, offset: 6, hysteresis: 0, time_ms: 100 }));
    }

    #[test]
    fn a_measurement_report() {
        let r = measurement_report(2, Measured { pci: 1, rsrp: 60 }, &[Measured { pci: 2, rsrp: 70 }]);
        // Checked against pycrate's 38.331 decoder: measId 2, serving PCI 1 at
        // 60, neighbour PCI 2 at 70, both from SSB results.
        assert_eq!(format!("{r:?}"), "004100040151e020129180");
    }
}
