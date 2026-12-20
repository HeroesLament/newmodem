//! A radio at the other end of a line: lets a microcontroller use the radio of
//! a PC, over USB for instance.
//!
//! Each request starts with [`MARK`], which plain text never holds, so that the
//! same line can also carry messages to people. Numbers have their lowest byte
//! first, samples are two 16-bit integers.
//!
//! | Request | Answer |
//! |---|---|
//! | `N` | time now, 8 bytes |
//! | `R`, start (8 bytes), length (4 bytes) | 0, and the samples; or 1 |
//! | `T`, start, length, samples | 0 or 1 |
//! | `S` | SIM card: identity (15 digits), key, OPc, and an address to ping (4 bytes) |

use crate::crypto::aes::Block;
#[cfg(any(test, feature = "std"))]
use crate::radio::MAX_BURST;
use crate::radio::{Radio, Sample, SampleTime};
use crate::stack::nas::Sim;

/// Comes before each request.
pub const MARK: u8 = 0xff;

/// A line to the other end.
pub trait Line {
    /// What can go wrong on the line.
    type Error;

    /// Waits until all of `bytes` has arrived.
    ///
    /// # Errors
    /// Fails if the line breaks, or nothing comes for too long.
    fn read(&mut self, bytes: &mut [u8]) -> Result<(), Self::Error>;

    /// Sends all of `bytes`.
    ///
    /// # Errors
    /// Fails if the line breaks.
    fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error>;
}

/// What can go wrong with a [`RemoteRadio`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    /// The line failed.
    Line(E),
    /// The radio at the other end could not do it.
    Refused(SampleTime),
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Self::Line(e)
    }
}

/// The radio at the other end of a line.
pub struct RemoteRadio<L> {
    line: L,
    now: SampleTime,
}

/// Bytes of a [`card`].
pub const CARD: usize = 51;

/// A SIM card and the address to ping, as they are sent.
pub fn card(sim: &Sim, address: [u8; 4]) -> [u8; CARD] {
    let mut bytes = [0; CARD];
    bytes[..15].copy_from_slice(&sim.identity);
    bytes[15..31].copy_from_slice(&sim.key);
    bytes[31..47].copy_from_slice(&sim.operator);
    bytes[47..].copy_from_slice(&address);
    bytes
}

/// Asks for a SIM card, and the address to ping. `None` if the other end has
/// none.
///
/// # Errors
/// Fails if nobody answers.
pub fn ask_for_card<L: Line>(line: &mut L) -> Result<Option<(Sim, [u8; 4])>, L::Error> {
    line.write(&[MARK, b'S'])?;
    let mut bytes = [0; CARD];
    line.read(&mut bytes)?;
    let block = |from: usize| -> Block { core::array::from_fn(|i| bytes[from + i]) };
    let identity = core::str::from_utf8(&bytes[..15]).unwrap_or("");
    let address = core::array::from_fn(|i| bytes[47 + i]);
    Ok(Sim::new(identity, block(15), block(31)).map(|sim| (sim, address)))
}

/// Samples sent at once.
const CHUNK: usize = 16;

impl<L: Line> RemoteRadio<L> {
    /// Asks the radio for the time.
    ///
    /// # Errors
    /// Fails if nobody answers.
    pub fn connect(mut line: L) -> Result<Self, L::Error> {
        line.write(&[MARK, b'N'])?;
        let mut now = [0; 8];
        line.read(&mut now)?;
        Ok(Self { line, now: SampleTime(u64::from_le_bytes(now)) })
    }

    /// The line.
    pub fn line(&mut self) -> &mut L {
        &mut self.line
    }

    fn request(&mut self, kind: u8, at: SampleTime, length: usize) -> Result<(), L::Error> {
        let mut bytes = [0; 14];
        bytes[..2].copy_from_slice(&[MARK, kind]);
        bytes[2..10].copy_from_slice(&at.0.to_le_bytes());
        bytes[10..].copy_from_slice(&(length as u32).to_le_bytes());
        self.line.write(&bytes)
    }

    fn confirm(&mut self, at: SampleTime) -> Result<(), Error<L::Error>> {
        let mut status = [0];
        self.line.read(&mut status)?;
        if status == [0] {
            Ok(())
        } else {
            Err(Error::Refused(at))
        }
    }
}

impl<L: Line> Radio for RemoteRadio<L> {
    type Error = Error<L::Error>;

    fn now(&self) -> SampleTime {
        self.now
    }

    fn receive(&mut self, at: SampleTime, burst: &mut [Sample]) -> Result<(), Self::Error> {
        self.request(b'R', at, burst.len())?;
        self.confirm(at)?;
        let mut bytes = [0; 4 * CHUNK];
        for part in burst.chunks_mut(CHUNK) {
            let bytes = &mut bytes[..4 * part.len()];
            self.line.read(bytes)?;
            for (s, b) in part.iter_mut().zip(bytes.chunks_exact(4)) {
                *s = Sample::new(i16::from_le_bytes([b[0], b[1]]), i16::from_le_bytes([b[2], b[3]]));
            }
        }
        self.now = at + burst.len() as u64;
        Ok(())
    }

    fn transmit(&mut self, at: SampleTime, burst: &[Sample]) -> Result<(), Self::Error> {
        self.request(b'T', at, burst.len())?;
        let mut bytes = [0; 4 * CHUNK];
        for part in burst.chunks(CHUNK) {
            for (s, b) in part.iter().zip(bytes.chunks_exact_mut(4)) {
                b[..2].copy_from_slice(&s.re.to_le_bytes());
                b[2..].copy_from_slice(&s.im.to_le_bytes());
            }
            self.line.write(&bytes[..4 * part.len()])?;
        }
        self.confirm(at)
    }
}

/// Lends `radio` to the other end of `line`, until the line breaks.
///
/// # Errors
/// Always ends with the error of the line.
#[cfg(any(test, feature = "std"))]
pub fn serve<R: Radio, L: Line>(radio: &mut R, line: &mut L, mut report: impl FnMut(R::Error)) -> Result<(), L::Error> {
    let mut burst = vec![Sample::ZERO; MAX_BURST];
    let mut bytes = vec![0; 4 * MAX_BURST];
    loop {
        let mut head = [0; 2];
        line.read(&mut head)?;
        if head == [MARK, b'N'] {
            line.write(&radio.now().0.to_le_bytes())?;
            continue;
        }
        let mut place = [0; 12];
        line.read(&mut place)?;
        let (at, length) = place.split_at(8);
        let at = SampleTime(at.iter().rev().fold(0, |n, &b| n << 8 | b as u64));
        let length = length.iter().rev().fold(0, |n, &b| n << 8 | b as usize);
        let fits = length <= MAX_BURST;
        match head[1] {
            b'R' => {
                let result = if fits { radio.receive(at, &mut burst[..length]).map_err(&mut report) } else { Err(()) };
                if result.is_err() {
                    line.write(&[1])?;
                    continue;
                }
                let mut answer = vec![0];
                answer.extend(burst[..length].iter().flat_map(|s| [s.re, s.im]).flat_map(i16::to_le_bytes));
                line.write(&answer)?;
            }
            b'T' if fits => {
                let bytes = &mut bytes[..4 * length];
                line.read(bytes)?;
                for (s, b) in burst.iter_mut().zip(bytes.chunks_exact(4)) {
                    *s = Sample::new(i16::from_le_bytes([b[0], b[1]]), i16::from_le_bytes([b[2], b[3]]));
                }
                let result = radio.transmit(at, &burst[..length]).map_err(&mut report);
                line.write(&[result.is_err() as u8])?;
            }
            _ => line.write(&[1])?,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::os::unix::net::UnixStream;

    impl Line for UnixStream {
        type Error = std::io::Error;
        fn read(&mut self, bytes: &mut [u8]) -> std::io::Result<()> {
            self.read_exact(bytes)
        }
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<()> {
            self.write_all(bytes)
        }
    }

    /// Receives what was sent last.
    #[derive(Default)]
    struct Echo(u64, Vec<Sample>);
    impl Radio for Echo {
        type Error = ();
        fn now(&self) -> SampleTime {
            SampleTime(self.0)
        }
        fn receive(&mut self, at: SampleTime, burst: &mut [Sample]) -> Result<(), ()> {
            if at.0 < self.0 {
                return Err(());
            }
            burst.copy_from_slice(&self.1[..burst.len()]);
            self.0 = at.0 + burst.len() as u64;
            Ok(())
        }
        fn transmit(&mut self, _: SampleTime, burst: &[Sample]) -> Result<(), ()> {
            self.1 = burst.to_vec();
            Ok(())
        }
    }

    #[test]
    fn the_other_end_is_as_good_as_here() {
        let (near, mut far) = UnixStream::pair().unwrap();
        let server = std::thread::spawn(move || serve(&mut Echo(77, vec![]), &mut far, |()| {}));
        let mut radio = RemoteRadio::connect(near).unwrap();
        assert_eq!(radio.now(), SampleTime(77));
        let sent: Vec<Sample> = (0..1000).map(|i| Sample::new(i * 31, -i)).collect();
        radio.transmit(SampleTime(100), &sent).unwrap();
        let mut got = vec![Sample::ZERO; 1000];
        radio.receive(SampleTime(1 << 40), &mut got).unwrap();
        assert_eq!(got, sent);
        assert_eq!(radio.now(), SampleTime((1 << 40) + 1000));
        assert!(matches!(radio.receive(SampleTime(0), &mut got), Err(Error::Refused(SampleTime(0)))));
        drop(radio);
        assert!(server.join().unwrap().is_err());
    }
}
