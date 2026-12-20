//! Medium access control, TS 38.321: what data blocks are made of.

use super::bits::{Malformed, Reader};

/// The answer to a preamble.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Answer {
    /// How much earlier to send, in steps of 16 at the finest clock: 4
    /// samples.
    pub advance: u16,
    /// Resource blocks of the first uplink block.
    pub blocks: u16,
    /// Row of the table of uplink times.
    pub time: u8,
    /// Row of the table of rates.
    pub rate: u8,
    /// Address of the phone from now on.
    pub address: u16,
}

impl Answer {
    /// Looks for the answer to `preamble` in a data block. `None` if it is
    /// not there, or makes the phone hop.
    ///
    /// # Errors
    /// Fails if the block is broken.
    pub fn find(block: &[u8], preamble: u8) -> Result<Option<Self>, Malformed> {
        let mut r = Reader::new(block);
        loop {
            let [more, answer] = r.flags()?;
            let number = r.number(6)? as u8;
            // The other kind asks phones to wait, which has no body.
            if answer {
                let _reserved = r.flag()?;
                let advance = r.number(12)? as u16;
                let hops = r.flag()?;
                let blocks = r.number(14)? as u16;
                let (time, rate) = (r.number(4)? as u8, r.number(4)? as u8);
                // Power, and whether to report the channel.
                r.skip(true, 4)?;
                let address = r.number(16)? as u16;
                if number == preamble {
                    return Ok((!hops).then_some(Self { advance, blocks, time, rate, address }));
                }
            }
            if !more {
                return Ok(None);
            }
        }
    }
}

/// Channel of messages to phones without a connection.
const COMMON: u8 = 0;
/// The message of a phone that asks for a connection, 48 bits long.
const REQUEST: u8 = 52;
/// Tells which phone was heard.
const CONTENTION: u8 = 62;
/// Timing advance command.
const ADVANCE: u8 = 61;
const PADDING: u8 = 63;
/// The address of a phone that has one (C-RNTI), uplink.
const OWN_ADDRESS: u8 = 58;

/// Wraps the first message of a phone. The rest of the block has to be
/// padding.
pub fn request(message: [u8; 6]) -> [u8; 8] {
    let [a, b, c, d, e, f] = message;
    [REQUEST, a, b, c, d, e, f, PADDING]
}

/// Puts parts into an uplink block of fixed size.
pub struct Builder<'a> {
    block: &'a mut [u8],
    used: usize,
}

impl<'a> Builder<'a> {
    /// Fills `block`, whose length is that of the block to be sent.
    pub fn new(block: &'a mut [u8]) -> Self {
        Self { block, used: 0 }
    }

    /// Most bytes that the next message can have.
    pub fn room(&self) -> usize {
        let left = self.block.len() - self.used;
        // One byte for the channel, and one or two for the length.
        if left > 257 {
            left - 3
        } else {
            left.saturating_sub(2)
        }
    }

    /// Says which phone this is, to a cell that it called without a
    /// connection to it: the address it has there.
    pub fn address(&mut self, address: u16) {
        let [a, b] = address.to_be_bytes();
        self.put(&[OWN_ADDRESS, a, b]);
    }

    /// Adds a `message` on logical channel `channel`, if there is room.
    pub fn message(&mut self, channel: u8, message: &[u8]) {
        if message.len() > self.room() {
            return;
        }
        match u8::try_from(message.len()) {
            Ok(n) => self.put(&[channel, n]),
            Err(_) => {
                let [a, b] = (message.len() as u16).to_be_bytes();
                self.put(&[0x40 | channel, a, b]);
            }
        }
        self.put(message);
    }

    /// Tells how many bytes wait in group `group`, if there is room.
    pub fn waiting(&mut self, group: u8, bytes: usize) {
        // TS 38.321, table 6.1.3.1-1: the first level that is enough.
        const LEVELS: [u32; 31] = [
            0, 10, 14, 20, 28, 38, 53, 74, 102, 142, 198, 276, 384, 535, 745, 1038, 1446, 2014, 2806, 3909, 5446, 7587,
            10570, 14726, 20516, 28581, 39818, 55474, 77284, 107669, 150000,
        ];
        let level = LEVELS.iter().position(|&l| bytes <= l as usize).unwrap_or(31) as u8;
        if self.block.len() - self.used >= 2 {
            self.put(&[61, group << 5 | level]);
        }
    }

    /// Tells how many decibels the phone has left up to its strongest, if
    /// there is room (TS 38.321, section 6.1.3.8; TS 38.133, tables 10.1.17.1-1
    /// and 10.1.18.1-1). The strongest is given as 23 dBm, the most of a
    /// phone of the usual class.
    pub fn headroom(&mut self, decibels: i8) {
        let left = (decibels as i16 + 33).clamp(0, 55) as u8;
        if self.block.len() - self.used >= 3 {
            self.put(&[57, left, 53]);
        }
    }

    /// Fills the rest.
    pub fn finish(self) {
        if let [first, rest @ ..] = &mut self.block[self.used..] {
            *first = PADDING;
            rest.fill(0);
        }
    }

    fn put(&mut self, bytes: &[u8]) {
        self.block[self.used..self.used + bytes.len()].copy_from_slice(bytes);
        self.used += bytes.len();
    }
}

/// A part of a downlink block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part<'a> {
    /// The start of the message of the phone that was heard.
    Contention([u8; 6]),
    /// A message to a phone without a connection.
    Common(&'a [u8]),
    /// Send so many steps earlier from now on, or later if negative.
    Advance(i8),
    /// Anything else, by its number.
    Other(u8, &'a [u8]),
}

/// The parts of a downlink block, in order. Ends at the padding, or where the
/// block is broken.
pub fn parts(block: &[u8]) -> impl Iterator<Item = Part<'_>> {
    let mut rest = block;
    core::iter::from_fn(move || {
        let (&first, after) = rest.split_first()?;
        let channel = first & 63;
        let (length, after) = match (channel, first >> 6 & 1) {
            (PADDING, _) => return None,
            // Control parts of fixed length.
            (CONTENTION, _) => (6, after),
            (ADVANCE, _) => (1, after),
            (60, _) => (0, after),
            (_, 0) => {
                let (&n, after) = after.split_first()?;
                (n as usize, after)
            }
            _ => {
                let (n, after) = after.split_first_chunk::<2>()?;
                (u16::from_be_bytes(*n) as usize, after)
            }
        };
        let (body, after) = after.split_at_checked(length)?;
        rest = after;
        Some(match channel {
            CONTENTION => Part::Contention(body.try_into().ok()?),
            COMMON => Part::Common(body),
            // The group in the high bits: there is only one.
            ADVANCE => Part::Advance((body.first()? & 63) as i8 - 31),
            _ => Part::Other(channel, body),
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_right_answer() {
        let body = |advance: u64, blocks: u64, time: u64, rate: u64, address: u64| {
            let v = advance << 43 | blocks << 28 | time << 24 | rate << 20 | address;
            <[u8; 7]>::try_from(&v.to_be_bytes()[1..]).unwrap()
        };
        // Wait a little, an answer to 5, one to 37, padding.
        let mut block = vec![0x80, 0xc5];
        block.extend(body(1, 2, 3, 4, 0x1234));
        block.push(0x65);
        block.extend(body(3, 53, 1, 5, 0x4601));
        block.push(0);
        let a = Answer::find(&block, 37).unwrap().unwrap();
        assert_eq!(a, Answer { advance: 3, blocks: 53, time: 1, rate: 5, address: 0x4601 });
        assert_eq!(Answer::find(&block, 5).unwrap().unwrap().address, 0x1234);
        assert_eq!(Answer::find(&block, 6), Ok(None));
        assert_eq!(Answer::find(&block[..12], 37), Err(Malformed));
    }

    #[test]
    fn takes_blocks_apart() {
        let block = [62, 1, 2, 3, 4, 5, 6, 0x40, 0, 2, 0xaa, 0xbb, 61, 33, 1, 1, 7, 63, 0, 0];
        let parts: Vec<Part> = parts(&block).collect();
        let want =
            [Part::Contention([1, 2, 3, 4, 5, 6]), Part::Common(&[0xaa, 0xbb]), Part::Advance(2), Part::Other(1, &[7])];
        assert_eq!(parts, want);
    }
}
