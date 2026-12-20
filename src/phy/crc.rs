//! Checksums of TS 38.212, section 5.1.

/// CRC24C, used by the broadcast and control channels, over bits that are
/// each a 0 or a 1.
pub fn crc24c(bits: impl IntoIterator<Item = u8>) -> u32 {
    const POLYNOMIAL: u32 = 0xb2_b117;
    bits.into_iter().fold(0, |crc, bit| {
        let top = crc >> 23 ^ bit as u32;
        (crc << 1 & 0xff_ffff) ^ if top & 1 == 1 { POLYNOMIAL } else { 0 }
    })
}

/// CRC16, used by data blocks of up to 3824 bits, over whole bytes.
pub fn crc16(bytes: &[u8]) -> u16 {
    static TABLE: [u16; 256] = {
        let mut t = [0; 256];
        let mut i = 0;
        while i < 256 {
            let (mut crc, mut n) = ((i as u16) << 8, 0);
            while n < 8 {
                crc = crc << 1 ^ if crc >> 15 == 1 { 0x1021 } else { 0 };
                n += 1;
            }
            t[i] = crc;
            i += 1;
        }
        t
    };
    bytes.iter().fold(0, |crc, &b| crc << 8 ^ TABLE[((crc >> 8) as u8 ^ b) as usize])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_message_with_its_checksum_leaves_nothing() {
        let message: Vec<u8> = (0..37).map(|i| (i * i / 3 % 2) as u8).collect();
        let crc = crc24c(message.iter().copied());
        let sent = message.into_iter().chain((0..24).rev().map(|i| (crc >> i & 1) as u8));
        assert_eq!(crc24c(sent), 0);
        // The usual check value of this polynomial, for "123456789".
        assert_eq!(crc16(b"123456789"), 0x31c3);
    }
}
