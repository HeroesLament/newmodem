//! AES with a key of 128 bits (FIPS 197), and what 5G does with it: integrity
//! (128-NIA2, which is CMAC) and encryption (128-NEA2, which is counter mode),
//! TS 33.501 annex D.

/// A block of the cipher, and also a key.
pub type Block = [u8; 16];

/// Multiplies by x in the field of the cipher.
const fn double(a: u8) -> u8 {
    (a << 1) ^ ((a >> 7) * 0x1b)
}

/// The substitution table, worked out by the compiler.
static SUBSTITUTE: [u8; 256] = {
    let mut t = [0; 256];
    // p runs through all numbers but 0 as powers of 3, q through the inverses.
    let (mut p, mut q) = (1u8, 1u8);
    loop {
        p ^= double(p);
        q ^= q << 1;
        q ^= q << 2;
        q ^= q << 4;
        q ^= (q >> 7) * 0x09;
        t[p as usize] = q ^ q.rotate_left(1) ^ q.rotate_left(2) ^ q.rotate_left(3) ^ q.rotate_left(4) ^ 0x63;
        if p == 1 {
            break;
        }
    }
    t[0] = 0x63;
    t
};

/// What a byte adds to its column in one round: substituted, and mixed with
/// the rest as the byte of the first row is. The other rows turn it round.
static ROUND: [u32; 256] = {
    let mut t = [0; 256];
    let mut i = 0;
    while i < 256 {
        let s = SUBSTITUTE[i];
        t[i] = u32::from_le_bytes([double(s), s, s, double(s) ^ s]);
        i += 1;
    }
    t
};

/// The columns of a block, first row lowest.
type Columns = [u32; 4];

fn columns(block: &Block) -> Columns {
    core::array::from_fn(|c| u32::from_le_bytes([block[4 * c], block[4 * c + 1], block[4 * c + 2], block[4 * c + 3]]))
}

/// A key, ready for use.
#[derive(Clone)]
pub struct Aes {
    keys: [Columns; 11],
}

impl Aes {
    /// Prepares `key`.
    pub fn new(key: &Block) -> Self {
        let sub = |b: u8| SUBSTITUTE[b as usize];
        let mut keys = [*key; 11];
        let mut round = 1u8;
        for i in 1..11 {
            let last = keys[i - 1];
            let mut word = [sub(last[13]) ^ round, sub(last[14]), sub(last[15]), sub(last[12])];
            round = double(round);
            for (k, (out, last)) in keys[i].iter_mut().zip(last).enumerate() {
                word[k % 4] ^= last;
                *out = word[k % 4];
            }
        }
        Self { keys: keys.map(|key| columns(&key)) }
    }

    /// Encrypts one block.
    pub fn encrypt(&self, block: &Block) -> Block {
        let byte = |word: u32, row: u32| (word >> (8 * row)) as u8 as usize;
        let first = columns(block);
        let mut s: Columns = core::array::from_fn(|c| first[c] ^ self.keys[0][c]);
        for key in &self.keys[1..10] {
            // Each row takes its bytes from one column further on.
            s = core::array::from_fn(|c| {
                ROUND[byte(s[c], 0)]
                    ^ ROUND[byte(s[(c + 1) % 4], 1)].rotate_left(8)
                    ^ ROUND[byte(s[(c + 2) % 4], 2)].rotate_left(16)
                    ^ ROUND[byte(s[(c + 3) % 4], 3)].rotate_left(24)
                    ^ key[c]
            });
        }
        // The last round does not mix.
        let mut out = Block::default();
        for (c, (out, key)) in out.chunks_exact_mut(4).zip(&self.keys[10]).enumerate() {
            let word = u32::from_le_bytes(core::array::from_fn(|r| SUBSTITUTE[byte(s[(c + r) % 4], r as u32)]));
            out.copy_from_slice(&(word ^ key).to_le_bytes());
        }
        out
    }

    /// Checksum of `head` followed by `message` that only holders of the key
    /// can make (128-NIA2).
    pub fn sign(&self, stream: Stream, message: &[&[u8]]) -> [u8; 4] {
        let mut sum = Block::default();
        let mut used = 0;
        let mut length = 0;
        let mut add = |b: u8| {
            // The last block is treated differently, so one is only worked off
            // when another byte comes.
            if used == 16 {
                sum = self.encrypt(&sum);
                used = 0;
            }
            sum[used] ^= b;
            used += 1;
            length += 1;
        };
        stream.head().into_iter().for_each(&mut add);
        message.iter().flat_map(|part| part.iter()).for_each(|&b| add(b));

        let shift = |b: Block| {
            let n = u128::from_be_bytes(b);
            ((n << 1) ^ ((n >> 127) * 0x87)).to_be_bytes()
        };
        let mut key = shift(self.encrypt(&Block::default()));
        if used < 16 {
            key = shift(key);
            sum[used] ^= 0x80;
        }
        let [a, b, c, d, ..] = self.encrypt(&xor(&sum, &key));
        [a, b, c, d]
    }

    /// Encrypts `data`, or brings it back (128-NEA2).
    pub fn crypt(&self, stream: Stream, data: &mut [u8]) {
        let mut counter = Block::default();
        counter[..8].copy_from_slice(&stream.head());
        for (i, part) in data.chunks_mut(16).enumerate() {
            counter[12..].copy_from_slice(&(i as u32).to_be_bytes());
            part.iter_mut().zip(self.encrypt(&counter)).for_each(|(d, k)| *d ^= k);
        }
    }
}

/// Bitwise sum of two blocks.
pub(super) fn xor(a: &Block, b: &Block) -> Block {
    core::array::from_fn(|i| a[i] ^ b[i])
}

/// What makes every message different for the cipher.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stream {
    /// Number of the message.
    pub count: u32,
    /// Number of the channel, 0 to 31.
    pub bearer: u8,
    /// True from the cell to the phone.
    pub downlink: bool,
}

impl Stream {
    fn head(self) -> [u8; 8] {
        let [a, b, c, d] = self.count.to_be_bytes();
        [a, b, c, d, self.bearer << 3 | (self.downlink as u8) << 2, 0, 0, 0]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len() / 2).map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap()).collect()
    }

    #[test]
    fn encrypts_as_in_the_standard() {
        let key = core::array::from_fn(|i| i as u8);
        let block = core::array::from_fn(|i| 0x11 * i as u8);
        assert_eq!(Aes::new(&key).encrypt(&block)[..], hex("69c4e0d86a7b0430d8cdb78070b4c55a"));
    }

    /// TS 33.401, annex C: sets 1 for encryption and 2 for integrity.
    #[test]
    fn protects_as_in_the_standard() {
        let aes = Aes::new(&hex("d3c5d592327fb11c4035c6680af8c6d1").try_into().unwrap());
        let mut data = hex("981ba6824c1bfb1ab485472029b71d808ce33e2cc3c0b5fc1f3de8a6dc66b1f0");
        aes.crypt(Stream { count: 0x398a59b4, bearer: 0x15, downlink: true }, &mut data);
        assert_eq!(data[..31], hex("e9fed8a63d155304d71df20bf3e82214b20ed7dad2f233dc3c22d7bdeeed8e")[..]);
        let stream = Stream { count: 0x398a59b4, bearer: 0x1a, downlink: true };
        assert_eq!(aes.sign(stream, &[&hex("484583d5"), &hex("afe082ae")])[..], hex("b93787e6"));
    }
}
