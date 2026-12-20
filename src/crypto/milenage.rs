//! What a SIM card works out from its secret key: MILENAGE, TS 35.206.

use super::aes::{xor, Aes, Block};

/// What the card makes of a challenge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Answers {
    /// Proof that the network knows the key.
    pub proof: [u8; 8],
    /// Proof that the phone knows it.
    pub response: [u8; 8],
    /// Key for encryption.
    pub cipher: Block,
    /// Key for integrity.
    pub integrity: Block,
    /// Hides the sequence number.
    pub mask: [u8; 6],
}

/// Answers the `challenge`. `sequence` and `field` come with it and go into
/// `proof` only.
pub fn answer(key: &Block, operator: &Block, challenge: &Block, sequence: impl Fn([u8; 6]) -> [u8; 6], field: [u8; 2]) -> Answers {
    let aes = Aes::new(key);
    let temp = aes.encrypt(&xor(challenge, operator));
    let start = xor(&temp, operator);
    let part = |turn: usize, constant: u8| {
        let mut x: Block = core::array::from_fn(|i| start[(i + turn) % 16]);
        x[15] ^= constant;
        xor(&aes.encrypt(&x), operator)
    };
    let second = part(0, 1);
    let mask = [second[0], second[1], second[2], second[3], second[4], second[5]];
    let response = core::array::from_fn(|i| second[8 + i]);

    let sequence = sequence(mask);
    let twice: [u8; 8] = core::array::from_fn(|i| if i < 6 { sequence[i] } else { field[i - 6] });
    let x: Block = core::array::from_fn(|i| twice[(i + 8) % 16 % 8] ^ operator[(i + 8) % 16]);
    let first = xor(&aes.encrypt(&xor(&temp, &x)), operator);
    Answers {
        proof: core::array::from_fn(|i| first[i]),
        response,
        cipher: part(4, 2),
        integrity: part(8, 4),
        mask,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// TS 35.208, test set 1.
    #[test]
    fn answers_as_in_the_standard() {
        let n = |x: u128| x.to_be_bytes();
        let a = answer(
            &n(0x465b5ce8b199b49faa5f0a2ee238a6bc),
            &n(0xcd63cb71954a9f4e48a5994e37a02baf),
            &n(0x23553cbe9637a89d218ae64dae47bf35),
            |_| [0xff, 0x9b, 0xb4, 0xd0, 0xb6, 0x07],
            [0xb9, 0xb9],
        );
        assert_eq!(a.proof, 0x4a9ffac354dfafb3u64.to_be_bytes());
        assert_eq!(a.response, 0xa54211d5e3ba50bfu64.to_be_bytes());
        assert_eq!(a.cipher, n(0xb40ba9a3c58b2a05bbf0d987b21bf8cb));
        assert_eq!(a.integrity, n(0xf769bcd751044604127672711c6d3441));
        assert_eq!(a.mask, [0xaa, 0x68, 0x9c, 0x64, 0x83, 0x70]);
    }
}
