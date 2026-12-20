//! Scrambling sequence of TS 38.211, section 5.2.1.

/// The sequence `c(n)` for one initial value, as an iterator of bits.
#[derive(Clone, Debug)]
pub struct Gold {
    x1: u32,
    x2: u32,
}

impl Gold {
    /// Starts the sequence at `c(0)`.
    pub fn new(init: u32) -> Self {
        // The standard throws the first 1600 away. The state after them is the
        // sum of what each bit of `init` leads to.
        let bits = JUMP_X2.iter().enumerate().filter(|(i, _)| init >> i & 1 == 1);
        Self { x1: JUMP_X1, x2: bits.fold(0, |x, (_, &j)| x ^ j) }
    }

    /// Moves `n` bits ahead.
    pub fn skip_bits(&mut self, n: usize) {
        for _ in 0..n / 16 {
            self.next_bits();
        }
        for _ in 0..n % 16 {
            self.step();
        }
    }

    /// Returns the next bit, 0 or 1.
    pub fn next_bit(&mut self) -> u8 {
        let bit = (self.x1 ^ self.x2) & 1;
        self.step();
        bit as u8
    }

    /// Returns the next 16 bits, the first one lowest.
    #[inline(always)]
    pub fn next_bits(&mut self) -> u16 {
        // New bits depend on ones at least 28 places back, so 16 can be made
        // at once.
        let (x1, x2) = (self.x1, self.x2);
        self.x1 = x1 >> 16 | ((x1 ^ x1 >> 3) & 0xffff) << 15;
        self.x2 = x2 >> 16 | ((x2 ^ x2 >> 1 ^ x2 >> 2 ^ x2 >> 3) & 0xffff) << 15;
        (x1 ^ x2) as u16
    }

    /// Returns the next 32 bits, the first one lowest.
    #[inline(always)]
    pub fn next_word(&mut self) -> u32 {
        self.next_bits() as u32 | (self.next_bits() as u32) << 16
    }

    /// Moves 8 bits ahead and returns them, the first one lowest.
    pub fn next_byte(&mut self) -> u8 {
        let (x1, x2) = (self.x1, self.x2);
        self.x1 = x1 >> 8 | ((x1 ^ x1 >> 3) & 0xff) << 23;
        self.x2 = x2 >> 8 | ((x2 ^ x2 >> 1 ^ x2 >> 2 ^ x2 >> 3) & 0xff) << 23;
        (x1 ^ x2) as u8
    }

    fn step(&mut self) {
        self.x1 = step_x1(self.x1);
        self.x2 = step_x2(self.x2);
    }
}

const fn step_x1(x: u32) -> u32 {
    x >> 1 | ((x ^ x >> 3) & 1) << 30
}

const fn step_x2(x: u32) -> u32 {
    x >> 1 | ((x ^ x >> 1 ^ x >> 2 ^ x >> 3) & 1) << 30
}

const JUMP_X1: u32 = {
    let (mut x, mut n) = (1, 0);
    while n < 1600 {
        x = step_x1(x);
        n += 1;
    }
    x
};

/// Where each bit of the initial value has got to after 1600 steps.
static JUMP_X2: [u32; 31] = {
    let mut t = [0; 31];
    let mut i = 0;
    while i < 31 {
        let (mut x, mut n) = (1 << i, 0);
        while n < 1600 {
            x = step_x2(x);
            n += 1;
        }
        t[i] = x;
        i += 1;
    }
    t
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_the_recurrence_in_the_standard() {
        let init = 0x1234_5678;
        let mut x1 = vec![0u8; 2000];
        let mut x2 = vec![0u8; 2000];
        x1[0] = 1;
        for (i, bit) in x2.iter_mut().enumerate().take(31) {
            *bit = (init >> i & 1) as u8;
        }
        for n in 0..1969 {
            x1[n + 31] = x1[n + 3] ^ x1[n];
            x2[n + 31] = x2[n + 3] ^ x2[n + 2] ^ x2[n + 1] ^ x2[n];
        }
        let mut g = Gold::new(init);
        let (mut h, mut b) = (g.clone(), g.clone());
        for n in 1600..1984 {
            assert_eq!(g.next_bit(), x1[n] ^ x2[n]);
        }
        for from in (1600..1984).step_by(16) {
            let bits = h.next_bits();
            assert_eq!(bits, u16::from_le_bytes([b.next_byte(), b.next_byte()]));
            assert!((0..16).all(|i| (bits >> i & 1) as u8 == x1[from + i] ^ x2[from + i]));
        }
    }
}
