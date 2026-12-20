//! Memory for one message.

/// Longest message.
pub const LONGEST: usize = 768;

/// A message of up to [`LONGEST`] bytes.
#[derive(Clone)]
pub struct Packet {
    bytes: [u8; LONGEST],
    len: usize,
}

impl Packet {
    /// No bytes yet.
    pub const fn new() -> Self {
        Self { bytes: [0; LONGEST], len: 0 }
    }

    /// A copy of `bytes`, cut off if it is too long.
    pub fn from(bytes: &[u8]) -> Self {
        let mut p = Self::new();
        p.add(bytes);
        p
    }

    /// Adds `bytes` at the end. What does not fit is lost, and the checksums
    /// above will tell.
    pub fn add(&mut self, bytes: &[u8]) {
        let n = bytes.len().min(LONGEST - self.len);
        self.bytes[self.len..self.len + n].copy_from_slice(&bytes[..n]);
        self.len += n;
    }

    /// Adds `bytes` after their length in two bytes.
    pub fn add_long(&mut self, bytes: &[u8]) {
        self.add(&(bytes.len() as u16).to_be_bytes());
        self.add(bytes);
    }

    /// Forgets all bytes.
    pub fn clear(&mut self) {
        self.len = 0;
    }
}

impl Default for Packet {
    fn default() -> Self {
        Self::new()
    }
}

impl core::ops::Deref for Packet {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

impl core::ops::DerefMut for Packet {
    fn deref_mut(&mut self) -> &mut [u8] {
        &mut self.bytes[..self.len]
    }
}

impl core::fmt::Debug for Packet {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        self.iter().try_for_each(|b| write!(f, "{b:02x}"))
    }
}
