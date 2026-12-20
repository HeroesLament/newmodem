//! SHA-256 (FIPS 180-4), HMAC, and the way 5G makes keys from keys (TS 33.220,
//! annex B).

/// A hash, and also a long key.
pub type Hash = [u8; 32];

/// The first 32 bits of the fractional parts of the roots of the first primes:
/// cube roots for the rounds, square roots to start with.
const fn fraction_of_root(n: u64, cube: bool) -> u32 {
    // The largest r with r^k <= n * 2^(32 k), found bit by bit.
    let mut r: u64 = 0;
    let mut bit = 36;
    while bit > 0 {
        bit -= 1;
        let t = (r | 1 << bit) as u128;
        // Compared with a few bits less, as the cube does not fit.
        let fits = if cube {
            let square = t * t;
            let (high, low) = (square >> 64, square & 0xffff_ffff_ffff_ffff);
            // square * t <= n << 96
            let carry = low * t;
            let top = high * t + (carry >> 64);
            let limit = (n as u128) << 32;
            top < limit || (top == limit && carry & 0xffff_ffff_ffff_ffff == 0)
        } else {
            t * t <= (n as u128) << 64
        };
        if fits {
            r |= 1 << bit;
        }
    }
    r as u32
}

const PRIMES: [u64; 64] = {
    let mut t = [0; 64];
    let (mut n, mut found) = (2, 0);
    while found < 64 {
        let mut d = 2;
        while d * d <= n && n % d != 0 {
            d += 1;
        }
        if d * d > n {
            t[found] = n;
            found += 1;
        }
        n += 1;
    }
    t
};

static ROUNDS: [u32; 64] = {
    let mut t = [0; 64];
    let mut i = 0;
    while i < 64 {
        t[i] = fraction_of_root(PRIMES[i], true);
        i += 1;
    }
    t
};

const START: [u32; 8] = {
    let mut t = [0; 8];
    let mut i = 0;
    while i < 8 {
        t[i] = fraction_of_root(PRIMES[i], false);
        i += 1;
    }
    t
};

/// A hash in the making.
#[derive(Clone)]
pub struct Sha256 {
    state: [u32; 8],
    block: [u8; 64],
    length: usize,
}

impl Default for Sha256 {
    fn default() -> Self {
        Self::new()
    }
}

impl Sha256 {
    /// Of nothing yet.
    pub const fn new() -> Self {
        Self { state: START, block: [0; 64], length: 0 }
    }

    /// Adds `bytes`.
    pub fn add(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.block[self.length % 64] = b;
            self.length += 1;
            if self.length % 64 == 0 {
                self.work();
            }
        }
    }

    /// The hash of everything added.
    pub fn finish(mut self) -> Hash {
        let bits = 8 * self.length as u64;
        self.add(&[0x80]);
        while self.length % 64 != 56 {
            self.add(&[0]);
        }
        self.add(&bits.to_be_bytes());
        let mut out = [0; 32];
        for (out, word) in out.chunks_exact_mut(4).zip(self.state) {
            out.copy_from_slice(&word.to_be_bytes());
        }
        out
    }

    fn work(&mut self) {
        let mut w = [0u32; 16];
        for (w, b) in w.iter_mut().zip(self.block.chunks_exact(4)) {
            *w = u32::from_be_bytes([b[0], b[1], b[2], b[3]]);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = self.state;
        for i in 0..64 {
            if i >= 16 {
                let (x, y) = (w[(i + 1) % 16], w[(i + 14) % 16]);
                let s0 = x.rotate_right(7) ^ x.rotate_right(18) ^ x >> 3;
                let s1 = y.rotate_right(17) ^ y.rotate_right(19) ^ y >> 10;
                w[i % 16] = w[i % 16].wrapping_add(s0).wrapping_add(w[(i + 9) % 16]).wrapping_add(s1);
            }
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let choice = e & f ^ !e & g;
            let t1 = h.wrapping_add(s1).wrapping_add(choice).wrapping_add(ROUNDS[i]).wrapping_add(w[i % 16]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let most = a & b ^ a & c ^ b & c;
            (h, g, f, e) = (g, f, e, d.wrapping_add(t1));
            (d, c, b, a) = (c, b, a, t1.wrapping_add(s0).wrapping_add(most));
        }
        for (s, v) in self.state.iter_mut().zip([a, b, c, d, e, f, g, h]) {
            *s = s.wrapping_add(v);
        }
    }
}

/// Keyed hash of the `parts` in a row (RFC 2104). `key` is at most 64 bytes
/// long.
pub fn hmac<'a>(key: &[u8], parts: impl IntoIterator<Item = &'a [u8]>) -> Hash {
    let pad = |with: u8| {
        let mut block = [with; 64];
        block.iter_mut().zip(key).for_each(|(b, k)| *b ^= k);
        block
    };
    let mut inner = Sha256::new();
    inner.add(&pad(0x36));
    parts.into_iter().for_each(|p| inner.add(p));
    let mut outer = Sha256::new();
    outer.add(&pad(0x5c));
    outer.add(&inner.finish());
    outer.finish()
}

/// Makes a key from `key` for the purpose `code`, with `parameters` mixed in.
pub fn derive<const N: usize>(key: &[u8], code: u8, parameters: [&[u8]; N]) -> Hash {
    let lengths = parameters.map(|p| (p.len() as u16).to_be_bytes());
    let rest = parameters.iter().zip(&lengths).flat_map(|(p, l)| [*p, &l[..]]);
    hmac(key, core::iter::once(&[code][..]).chain(rest))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn text(hash: Hash) -> String {
        hash.iter().map(|b| format!("{b:02x}")).collect()
    }

    #[test]
    fn hashes_as_in_the_standard() {
        let mut h = Sha256::new();
        h.add(b"abc");
        assert_eq!(text(h.finish()), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        // RFC 4231, case 2.
        let keyed = hmac(b"Jefe", [&b"what do ya want "[..], b"for nothing?"]);
        assert_eq!(text(keyed), "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843");
    }
}
