//! Reads messages in unaligned packed encoding rules (ITU-T X.691), which is
//! how 5G writes its control messages.

/// The message ended too early or holds something unexpected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Malformed;

/// A place in a message.
#[derive(Clone, Debug)]
pub struct Reader<'a> {
    bytes: &'a [u8],
    at: usize,
}

impl<'a> Reader<'a> {
    /// Starts at the first bit.
    pub fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, at: 0 }
    }

    /// Reads one bit.
    ///
    /// # Errors
    /// Fails at the end of the message.
    pub fn flag(&mut self) -> Result<bool, Malformed> {
        let byte = self.bytes.get(self.at / 8).ok_or(Malformed)?;
        let bit = byte >> (7 - self.at % 8) & 1;
        self.at += 1;
        Ok(bit == 1)
    }

    /// Reads a number of `width` bits, at most 64.
    ///
    /// # Errors
    /// Fails at the end of the message.
    pub fn number(&mut self, width: u32) -> Result<u64, Malformed> {
        (0..width).try_fold(0, |n, _| Ok(n << 1 | self.flag()? as u64))
    }

    /// Reads a number of `width` bits if it is there.
    ///
    /// # Errors
    /// Fails at the end of the message.
    pub fn optional(&mut self, present: bool, width: u32) -> Result<Option<u64>, Malformed> {
        present.then(|| self.number(width)).transpose()
    }

    /// Reads marks for parts that may be there.
    ///
    /// # Errors
    /// Fails at the end of the message.
    pub fn flags<const N: usize>(&mut self) -> Result<[bool; N], Malformed> {
        let mut flags = [false; N];
        for flag in &mut flags {
            *flag = self.flag()?;
        }
        Ok(flags)
    }

    /// Goes on `width` bits further.
    ///
    /// # Errors
    /// Fails if that is past the end of the message.
    pub fn jump(&mut self, width: usize) -> Result<(), Malformed> {
        self.at += width;
        if self.at <= 8 * self.bytes.len() {
            Ok(())
        } else {
            Err(Malformed)
        }
    }

    /// Reads past the parts added to a sequence by later versions, if any.
    ///
    /// # Errors
    /// Fails at the end of the message, or if a part is longer than 16 KB.
    pub fn skip_extensions(&mut self, present: bool) -> Result<(), Malformed> {
        if !present {
            return Ok(());
        }
        if self.flag()? {
            return Err(Malformed);
        }
        let count = self.number(6)? as u32 + 1;
        let parts = self.number(count)?.count_ones();
        for _ in 0..parts {
            let long = self.flag()?;
            let bytes = if long {
                if self.flag()? {
                    return Err(Malformed);
                }
                self.number(14)?
            } else {
                self.number(7)?
            };
            self.jump(8 * bytes as usize)?;
        }
        Ok(())
    }

    /// Reads past `width` bits if `present`.
    ///
    /// # Errors
    /// Fails at the end of the message.
    pub fn skip(&mut self, present: bool, width: u32) -> Result<(), Malformed> {
        if present {
            self.number(width)?;
        }
        Ok(())
    }
}

/// Writes messages in the same rules.
#[derive(Clone, Debug, Default)]
pub struct Writer {
    packet: super::packet::Packet,
    /// Bits of the last byte, not added yet.
    last: u8,
    used: u32,
}

impl Writer {
    /// Adds the low `width` bits of `n`.
    pub fn number(&mut self, n: u64, width: u32) -> &mut Self {
        for i in (0..width).rev() {
            self.last = self.last << 1 | (n >> i & 1) as u8;
            self.used += 1;
            if self.used == 8 {
                self.packet.add(&[self.last]);
                (self.last, self.used) = (0, 0);
            }
        }
        self
    }

    /// Adds `bytes` after their number.
    pub fn bytes(&mut self, bytes: &[u8]) -> &mut Self {
        if bytes.len() < 128 {
            self.number(bytes.len() as u64, 8);
        } else {
            self.number(0b10, 2).number(bytes.len() as u64, 14);
        }
        bytes.iter().for_each(|&b| _ = self.number(b as u64, 8));
        self
    }

    /// The message, filled up to whole bytes.
    pub fn finish(&mut self) -> super::packet::Packet {
        while self.used > 0 {
            self.number(0, 1);
        }
        core::mem::take(&mut self.packet)
    }
}
