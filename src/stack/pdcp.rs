//! Packet data convergence, TS 38.323: numbers messages and protects them.

use super::packet::Packet;
use crate::crypto::aes::{Aes, Stream};

/// One end of a bearer.
#[derive(Debug, Default)]
pub struct Bearer {
    /// Number of the bearer, from 0, for the cipher.
    id: u8,
    /// For data, bits of the numbers; `None` for control messages.
    data: Option<u32>,
    up: u32,
    down: u32,
    keys: Keys,
}

/// Keys of a bearer. Without one, messages are not signed, or not encrypted.
#[derive(Clone, Default)]
pub struct Keys {
    /// For signatures.
    pub integrity: Option<Aes>,
    /// For encryption.
    pub cipher: Option<Aes>,
}

impl core::fmt::Debug for Keys {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("Keys")
    }
}

impl Bearer {
    /// Bearer number `id`, from 1, for control messages or, with numbers of so
    /// many bits, for `data`.
    pub fn new(id: u8, data: Option<u32>, keys: Keys) -> Self {
        Self { id: id - 1, data, up: 0, down: 0, keys }
    }

    /// Changes the keys. Numbers go on.
    pub fn secure(&mut self, keys: Keys) {
        self.keys = keys;
    }

    /// Changes the keys and starts the numbers again, as control messages do
    /// in a new cell.
    pub fn again(&mut self, keys: Keys) {
        (self.up, self.down, self.keys) = (0, 0, keys);
    }

    /// True if messages are encrypted.
    pub fn is_encrypted(&self) -> bool {
        self.keys.cipher.is_some()
    }

    /// True if the last `packet` that was unwrapped was signed with `key`. The
    /// message that brings keys in is checked like this.
    pub fn was_signed(&self, packet: &[u8], key: &Aes) -> bool {
        let stream = Stream { count: self.down.wrapping_sub(1), bearer: self.id, downlink: true };
        let Some((message, sign)) = packet.split_last_chunk::<4>() else { return false };
        key.sign(stream, &[message]) == *sign
    }

    /// Wraps a message to the cell.
    pub fn wrap(&mut self, message: &[u8]) -> Packet {
        let mut p = Packet::new();
        match self.data {
            Some(18) => p.add(&(1 << 23 | self.up & 0x3_ffff).to_be_bytes()[1..]),
            Some(_) => p.add(&(1 << 15 | self.up as u16 & 0xfff).to_be_bytes()),
            None => p.add(&(self.up as u16 & 0xfff).to_be_bytes()),
        }
        let head = p.len();
        p.add(message);
        let stream = Stream { count: self.up, bearer: self.id, downlink: false };
        self.up += 1;
        if let Some(key) = &self.keys.integrity {
            let sign = key.sign(stream, &[&p]);
            p.add(&sign);
        } else if self.data.is_none() {
            p.add(&[0; 4]);
        }
        if let Some(key) = &self.keys.cipher {
            key.crypt(stream, &mut p[head..]);
        }
        p
    }

    /// Takes the message out of `packet`. `None` if it is not from the cell.
    pub fn unwrap(&mut self, packet: &[u8]) -> Option<Packet> {
        let (head, width) = match self.data {
            Some(18) => (3, 18),
            _ => (2, 12),
        };
        if packet.len() < head || self.data.is_some() && packet[0] >> 7 == 0 {
            return None;
        }
        let number = packet[..head].iter().fold(0, |n, &b| n << 8 | b as u32) & ((1 << width) - 1);
        // The count whose low bits these are, near the one expected.
        let mut count = self.down & !((1 << width) - 1) | number;
        if count + (1 << (width - 1)) < self.down {
            count += 1 << width;
        }
        let mut p = Packet::from(packet);
        let stream = Stream { count, bearer: self.id, downlink: true };
        if let Some(key) = &self.keys.cipher {
            key.crypt(stream, &mut p[head..]);
        }
        let signed = self.keys.integrity.is_some() || self.data.is_none();
        let end = if signed { p.len().checked_sub(4).filter(|&e| e >= head)? } else { p.len() };
        if let Some(key) = &self.keys.integrity {
            if key.sign(stream, &[&p[..end]]) != p[end..] {
                return None;
            }
        }
        // Once more what was there already.
        if count < self.down {
            return None;
        }
        self.down = count + 1;
        Some(Packet::from(&p[head..end]))
    }
}
