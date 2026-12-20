//! The chip's own USB serial port, written to and read from without waiting
//! for ever.

use core::fmt;

use nrwave::remote::Line;

use crate::radio::{clock, peek, poke};

const FIFO: usize = 0x6003_8000;
const STATE: usize = 0x6003_8004;
const ROOM: u32 = 1 << 1;
const WAITING: u32 = 1 << 2;
const FLUSH: u32 = 1;

/// Ticks to wait for someone to take or send the next bytes: 2 s.
const PATIENCE: u64 = 32_000_000;
/// The same for text, which may go unread: 0.1 s.
const PATIENCE_TEXT: u64 = 1_600_000;

/// The port. There is one, and one thread that uses it.
pub struct Usb;

/// Nothing came, or nobody took anything, for too long.
#[derive(Clone, Copy, Debug)]
pub struct Silence;

impl Usb {
    /// The next byte, if there is one.
    pub fn poll(&mut self) -> Option<u8> {
        (peek(STATE) & WAITING != 0).then(|| peek(FIFO) as u8)
    }

    fn send(&mut self, bytes: &[u8], patience: u64) -> Result<(), Silence> {
        for part in bytes.chunks(64) {
            let start = clock();
            while peek(STATE) & ROOM == 0 {
                if clock() - start > patience {
                    return Err(Silence);
                }
            }
            part.iter().for_each(|&b| poke(FIFO, b as u32));
            poke(STATE, peek(STATE) | FLUSH);
        }
        Ok(())
    }
}

impl Line for Usb {
    type Error = Silence;

    fn read(&mut self, bytes: &mut [u8]) -> Result<(), Silence> {
        for byte in bytes {
            let start = clock();
            *byte = loop {
                match self.poll() {
                    Some(b) => break b,
                    None if clock() - start > PATIENCE => return Err(Silence),
                    None => {}
                }
            };
        }
        Ok(())
    }

    fn write(&mut self, bytes: &[u8]) -> Result<(), Silence> {
        self.send(bytes, PATIENCE)
    }
}

impl fmt::Write for Usb {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        // It does not matter if nobody is listening.
        let _ = self.send(s.as_bytes(), PATIENCE_TEXT);
        Ok(())
    }
}
