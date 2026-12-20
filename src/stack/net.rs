//! The little of the internet protocols that a first sign of life takes.

/// Bytes of a [`ping`].
pub const PING: usize = 36;

fn checksum(bytes: &[u8]) -> [u8; 2] {
    let sum = bytes.chunks_exact(2).map(|b| u16::from_be_bytes([b[0], b[1]]) as u32).sum::<u32>();
    let sum = (sum & 0xffff) + (sum >> 16);
    (!(sum + (sum >> 16)) as u16).to_be_bytes()
}

/// An echo request with this `number` from one address to another (RFC 792).
pub fn ping(from: [u8; 4], to: [u8; 4], number: u16) -> [u8; PING] {
    let mut p = [0; PING];
    p[..10].copy_from_slice(&[0x45, 0, 0, PING as u8, 0, 0, 0x40, 0, 64, 1]);
    p[12..16].copy_from_slice(&from);
    p[16..20].copy_from_slice(&to);
    let sum = checksum(&p[..20]);
    p[10..12].copy_from_slice(&sum);
    p[20] = 8;
    p[24..26].copy_from_slice(b"nm");
    p[26..28].copy_from_slice(&number.to_be_bytes());
    p[28..].copy_from_slice(b"newmodem");
    let sum = checksum(&p[20..]);
    p[22..24].copy_from_slice(&sum);
    p
}

/// The number of the [`ping`] that `packet` answers, if it does.
pub fn pong(packet: &[u8]) -> Option<u16> {
    let body = packet.get(4 * (*packet.first()? & 15) as usize..)?;
    let is_echo = packet[0] >> 4 == 4 && packet.get(9) == Some(&1) && body.first() == Some(&0);
    let ours = body.get(4..6) == Some(b"nm") && checksum(body) == [0, 0];
    (is_echo && ours).then(|| u16::from_be_bytes([body[6], body[7]]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pings_are_answered() {
        let mut p = ping([10, 45, 0, 2], [10, 45, 0, 1], 7);
        assert_eq!((checksum(&p[..20]), checksum(&p[20..]), pong(&p)), ([0, 0], [0, 0], None));
        // The answer is the same but for its kind, which changes the sum too.
        p[20] = 0;
        p[22] += 8;
        assert_eq!(pong(&p), Some(7));
    }
}
