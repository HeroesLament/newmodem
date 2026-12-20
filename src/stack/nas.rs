//! What the phone and the core network say to each other: TS 24.501, with the
//! keys of TS 33.501.

use core::fmt;

use super::packet::Packet;
use crate::crypto::aes::{Aes, Block, Stream};
use crate::crypto::milenage;
use crate::crypto::sha256::{derive, Hash};

/// What a SIM card holds.
#[derive(Clone)]
pub struct Sim {
    /// Country (3 digits), network (2) and number of the subscriber (10).
    pub identity: [u8; 15],
    /// The secret shared with the network.
    pub key: Block,
    /// The secret of the operator, as it goes with this key (OPc).
    pub operator: Block,
}

impl fmt::Debug for Sim {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // Secrets stay out of logs.
        f.write_str("Sim")
    }
}

impl Sim {
    /// Reads the identity from its digits. `None` if there are not 15.
    pub fn new(identity: &str, key: Block, operator: Block) -> Option<Self> {
        let identity: [u8; 15] = identity.as_bytes().try_into().ok()?;
        identity.iter().all(u8::is_ascii_digit).then_some(Self { identity, key, operator })
    }

    fn digit(&self, i: usize) -> u8 {
        self.identity[i] - b'0'
    }

    /// The network as it names itself when keys are made.
    fn network(&self) -> [u8; 32] {
        let mut name = *b"5G:mnc000.mcc000.3gppnetwork.org";
        let i = &self.identity;
        name[7..9].copy_from_slice(&i[3..5]);
        name[13..16].copy_from_slice(&i[..3]);
        name
    }
}

/// How far the phone is with the network.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Asked to be let in.
    Registering,
    /// Let in.
    Registered,
    /// Let in and with an address.
    Online([u8; 4]),
    /// Turned away, for the reason with this number.
    Refused(u8),
}

/// The UE network layer used by the RRC session. One slot on this radio is 1 ms.
pub trait Network: Sized {
    /// Start initial registration and return its first NAS message.
    fn begin(sim: Sim) -> Option<(Self, Packet)>;
    /// Current registration and data session state.
    fn state(&self) -> State;
    /// Key for the serving cell.
    fn cell_key(&self) -> Option<Hash>;
    /// Derive the next handover key.
    fn hop(&self, last: &Hash) -> Option<Hash>;
    /// Process one downlink NAS message and return the first reply.
    fn receive(&mut self, message: &[u8]) -> Option<Packet>;
    /// Request the IPv4 data session after registration.
    fn connect(&mut self) -> Option<Packet>;
    /// Run any timers for the current radio slot.
    fn tick(&mut self, _slot: u64) {}
    /// Additional messages produced by timers or a downlink.
    fn pending(&mut self) -> Option<Packet> {
        None
    }
}

impl Network for Nas {
    fn begin(sim: Sim) -> Option<(Self, Packet)> {
        let nas = Self::new(sim);
        let first = nas.register();
        Some((nas, first))
    }
    fn state(&self) -> State {
        self.state()
    }
    fn cell_key(&self) -> Option<Hash> {
        self.cell_key()
    }
    fn hop(&self, last: &Hash) -> Option<Hash> {
        self.hop(last)
    }
    fn receive(&mut self, message: &[u8]) -> Option<Packet> {
        self.receive(message)
    }
    fn connect(&mut self) -> Option<Packet> {
        self.connect()
    }
}

/// The phone's side of the talk.
#[derive(Debug)]
pub struct Nas {
    sim: Sim,
    state: State,
    /// Key made from the last challenge, with the number the network gave it.
    master: Option<(Hash, u8)>,
    security: Option<Security>,
}

#[derive(Clone)]
struct Security {
    integrity: Aes,
    cipher: Option<Aes>,
    up: u32,
    down: u32,
}

impl fmt::Debug for Security {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Security {{ up: {}, down: {} }}", self.up, self.down)
    }
}

/// First byte of messages about access, and of those about data sessions.
const ACCESS: u8 = 0x7e;
const SESSION: u8 = 0x2e;
/// Number of the one data session.
const SESSION_ID: u8 = 1;
/// What the phone can do: no encryption or AES, and integrity with AES.
const ABILITIES: [u8; 2] = [0xa0, 0x20];

impl Nas {
    /// For a phone with `sim` that has not said anything yet.
    pub fn new(sim: Sim) -> Self {
        Self { sim, state: State::Registering, master: None, security: None }
    }

    /// How far it is.
    pub fn state(&self) -> State {
        self.state
    }

    /// The first message: asks to be let in.
    pub fn register(&self) -> Packet {
        let mut m = Packet::from(&[ACCESS, 0, 0x41, 0x79]);
        // The identity, without hiding it, which the network allows.
        let d = |i| self.sim.digit(i);
        let mut identity = [0u8; 13];
        identity[..8].copy_from_slice(&[0x01, d(1) << 4 | d(0), 0xf0 | d(2), d(4) << 4 | d(3), 0xf0, 0xff, 0, 0]);
        for (i, b) in identity[8..].iter_mut().enumerate() {
            *b = d(6 + 2 * i) << 4 | d(5 + 2 * i);
        }
        m.add_long(&identity);
        m.add(&[0x2e, ABILITIES.len() as u8]);
        m.add(&ABILITIES);
        m
    }

    /// Key for the cell, once security is up.
    pub fn cell_key(&self) -> Option<Hash> {
        let (master, _) = self.master.as_ref()?;
        // It belongs to the first message after security came up.
        Some(derive(master, 0x6e, [&0u32.to_be_bytes(), &[1]]))
    }

    /// The next link in the chain of keys that cells get one at a time, after
    /// `last`: the key for the cell, at first.
    pub fn hop(&self, last: &Hash) -> Option<Hash> {
        let (master, _) = self.master.as_ref()?;
        Some(derive(master, 0x6f, [last]))
    }

    /// Reads a message from the network. Returns what to answer.
    pub fn receive(&mut self, message: &[u8]) -> Option<Packet> {
        match *message {
            [ACCESS, 0, ..] => self.plain(message),
            [ACCESS, kind, a, b, c, d, sequence, ref inner @ ..] => {
                let mut inner = Packet::from(inner);
                // Security starts with a message signed with the new keys.
                let fresh = if kind == 3 { Some(self.secure(&inner)?) } else { None };
                let security = fresh.or(self.security.take())?;
                self.security = Some(security);
                let security = self.security.as_mut()?;
                let mut count = security.down & !0xff | sequence as u32;
                if count < security.down {
                    count += 0x100;
                }
                let stream = Stream { count, bearer: 1, downlink: true };
                if security.integrity.sign(stream, &[&[sequence], &inner]) != [a, b, c, d] {
                    return None;
                }
                security.down = count + 1;
                if let Some(cipher) = security.cipher.as_ref().filter(|_| matches!(kind, 2 | 4)) {
                    cipher.crypt(stream, &mut inner);
                }
                self.plain(&inner)
            }
            _ => None,
        }
    }

    fn plain(&mut self, message: &[u8]) -> Option<Packet> {
        let [ACCESS, _, kind, body @ ..] = message else { return None };
        match kind {
            // Challenge.
            0x56 => self.challenge(body),
            // Security; was checked already.
            0x5d => {
                let mut m = Packet::from(&[ACCESS, 0, 0x5e]);
                // Software and serial number of the phone, if asked for.
                let abilities = *body.get(2)? as usize;
                if body.get(3 + abilities..)?.contains(&0xe1) {
                    m.add(&[0x77, 0, 9, 0x35, 0x09, 0, 0, 0, 0, 0, 0, 0xf0]);
                }
                // The first message again, now that nobody can change it.
                let mut first = self.register();
                first.add(&[0x2f, 2, 1, 1]);
                m.add(&[0x71]);
                m.add_long(&first);
                self.protect(4, &m)
            }
            // Identity wanted.
            0x5b => {
                let first = self.register();
                let mut m = Packet::from(&[ACCESS, 0, 0x5c]);
                m.add(&first[4..19]);
                Some(m)
            }
            // Let in.
            0x42 => {
                self.state = State::Registered;
                self.protect(2, &[ACCESS, 0, 0x43])
            }
            // Turned away, or the challenge was not answered to its liking.
            0x44 => {
                self.state = State::Refused(*body.first()?);
                None
            }
            0x58 => {
                self.state = State::Refused(0);
                None
            }
            // Something about the data session inside.
            0x68 => {
                let &[1, a, b, ref rest @ ..] = body else { return None };
                self.session(rest.get(..u16::from_be_bytes([a, b]) as usize)?);
                None
            }
            _ => None,
        }
    }

    /// Asks for a data session with an address.
    pub fn connect(&mut self) -> Option<Packet> {
        let inner = [SESSION, SESSION_ID, 1, 0xc1, 0xff, 0xff, 0x91];
        let mut m = Packet::from(&[ACCESS, 0, 0x67, 1]);
        m.add_long(&inner);
        m.add(&[0x12, SESSION_ID, 0x81, 0x22, 1, 1]);
        m.add(b"\x25\x09\x08internet");
        self.protect(2, &m)
    }

    fn session(&mut self, message: &[u8]) -> Option<()> {
        let [SESSION, _, _, kind, body @ ..] = message else { return None };
        if *kind != 0xc2 {
            self.state = State::Refused(*body.first()?);
            return None;
        }
        // Rules and speeds come first, then parts marked with their kind.
        let rules = u16::from_be_bytes([*body.get(1)?, *body.get(2)?]) as usize;
        let mut rest = body.get(3 + rules..)?;
        rest = rest.get(1 + *rest.first()? as usize..)?;
        while let [kind, after @ ..] = rest {
            rest = match kind {
                0x29 => {
                    let [_, _, a, b, c, d, ..] = *after else { return None };
                    self.state = State::Online([a, b, c, d]);
                    return Some(());
                }
                0x59 | 0x56 => after.get(1..)?,
                0x80.. => after,
                0x70..=0x7f => after.get(2 + u16::from_be_bytes([*after.first()?, *after.get(1)?]) as usize..)?,
                _ => after.get(1 + *after.first()? as usize..)?,
            };
        }
        None
    }

    /// Answers a challenge, if it comes from someone who knows the key.
    fn challenge(&mut self, body: &[u8]) -> Option<Packet> {
        let (&number, rest) = body.split_first()?;
        let (&length, rest) = rest.split_first()?;
        let (abba, rest) = rest.split_at_checked(length as usize)?;
        let [0x21, rest @ ..] = rest else { return None };
        let (challenge, rest) = rest.split_first_chunk::<16>()?;
        let [0x20, 16, token @ ..] = rest else { return None };
        let token = token.first_chunk::<16>()?;

        let hidden: [u8; 6] = core::array::from_fn(|i| token[i]);
        let field = [token[6], token[7]];
        let unhide = |mask: [u8; 6]| core::array::from_fn(|i| hidden[i] ^ mask[i]);
        let a = milenage::answer(&self.sim.key, &self.sim.operator, challenge, unhide, field);
        if a.proof != token[8..] {
            // Not our network.
            return Some(Packet::from(&[ACCESS, 0, 0x59, 20]));
        }

        let network = self.sim.network();
        let mut both = [0; 32];
        both[..16].copy_from_slice(&a.cipher);
        both[16..].copy_from_slice(&a.integrity);
        let response = derive(&both, 0x6b, [&network, challenge, &a.response]);
        let home = derive(&both, 0x6a, [&network, &hidden]);
        let anchor = derive(&home, 0x6c, [&network]);
        self.master = Some((derive(&anchor, 0x6d, [&self.sim.identity, abba]), number & 15));

        let mut m = Packet::from(&[ACCESS, 0, 0x57, 0x2d, 16]);
        m.add(&response[16..]);
        Some(m)
    }

    /// The security that a message announces.
    fn secure(&self, message: &[u8]) -> Option<Security> {
        let &[ACCESS, 0, 0x5d, algorithms, _, length, ref abilities @ ..] = message else { return None };
        // Somebody in between may have changed what the phone said it can do.
        if length < 2 || abilities.get(..2)? != ABILITIES || algorithms & 15 != 2 {
            return None;
        }
        let (master, _) = self.master.as_ref()?;
        let key = |kind: u8, algorithm: u8| Aes::new(&short(&derive(master, 0x69, [&[kind], &[algorithm]])));
        let cipher = match algorithms >> 4 {
            0 => None,
            2 => Some(key(1, 2)),
            _ => return None,
        };
        Some(Security { integrity: key(2, 2), cipher, up: 0, down: 0 })
    }

    fn protect(&mut self, kind: u8, message: &[u8]) -> Option<Packet> {
        let security = self.security.as_mut()?;
        let stream = Stream { count: security.up, bearer: 1, downlink: false };
        let mut inner = Packet::from(message);
        if let Some(cipher) = &security.cipher {
            cipher.crypt(stream, &mut inner);
        }
        let sequence = security.up as u8;
        let mut m = Packet::from(&[ACCESS, kind]);
        m.add(&security.integrity.sign(stream, &[&[sequence], &inner]));
        m.add(&[sequence]);
        m.add(&inner);
        security.up += 1;
        Some(m)
    }
}

/// The half of a key that is used where 128 bits are wanted.
pub(crate) fn short(key: &Hash) -> Block {
    core::array::from_fn(|i| key[16 + i])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn says_who_it_is() {
        let sim = Sim::new("999700000000001", [0; 16], [0; 16]).unwrap();
        assert_eq!(&sim.network(), b"5G:mnc070.mcc999.3gppnetwork.org");
        let m = format!("{:?}", Nas::new(sim).register());
        assert_eq!(m, "7e004179000d0199f907f0ff000000000000102e02a020");
    }
}
