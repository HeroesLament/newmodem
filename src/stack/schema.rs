//! Reads messages by their grammar.
//!
//! The grammar is a list of numbers, so that it takes little memory. Each part
//! of a message has a place in `WORDS`, where its kind is in the high four
//! bits:
//!
//! | High bits | Kind | Low bits | Words that follow |
//! |---|---|---|---|
//! | 0 | number | width | |
//! | 1 | number, or one from a later release | width | |
//! | 2 | sequence | parts | place (high bit: may be left out) and tag of each |
//! | 3 | choice | alternatives | place and tag of each |
//! | 4 | list | width of its length | least length, place, tag |
//! | 5 | bytes | | |
//! | 6 | bits | width of their number | least number |
//! | 7 | nothing of interest | width | |
//! | 15 | not supported | | |
//!
//! Bit 11 says that parts of later releases may follow.

use super::bits::{Malformed, Reader};
pub use super::schema_tables::Tag;
pub(super) use super::schema_tables::{CELL_GROUP, FIRST_MESSAGE, MESSAGE};
use super::schema_tables::{TAGS, WORDS};

/// What a part of a message holds.
#[derive(Clone, Debug)]
pub enum Value<'a> {
    /// A number, as it was sent: 0 stands for the least one allowed. For a
    /// part of a choice, which one it was is in the high 32 bits.
    Number(u64),
    /// So many bytes from here.
    Bytes(Reader<'a>, usize),
    /// More parts, which come next.
    Parts,
}

impl Value<'_> {
    /// The number, or 0 if it is something else.
    pub fn number(&self) -> u64 {
        if let Self::Number(n) = self {
            *n
        } else {
            0
        }
    }
}

/// Reads the part of the message whose grammar starts at `at`, and tells
/// `found` about all parts with a tag, in order.
///
/// # Errors
/// Fails if the message is broken, or uses something that is not supported.
pub(super) fn read<'a>(r: &mut Reader<'a>, at: u16, found: &mut dyn FnMut(Tag, Value<'a>)) -> Result<(), Malformed> {
    part(r, at, 0, 0, found)
}

fn part<'a>(
    r: &mut Reader<'a>,
    at: u16,
    tag: u16,
    which: u64,
    found: &mut dyn FnMut(Tag, Value<'a>),
) -> Result<(), Malformed> {
    let at = at as usize;
    let word = WORDS[at];
    let low = (word & 0x7ff) as u32;
    let mut tell = |v| {
        if tag > 0 {
            found(TAGS[tag as usize - 1], v);
        }
    };
    let kind = word >> 12;
    let open = matches!(kind, 1..=4) && (kind == 1 || word & 0x800 != 0) && r.flag()?;
    match kind {
        0 | 1 => {
            if open {
                // A small number follows, of which nothing is known.
                return Err(Malformed);
            }
            tell(Value::Number(which << 32 | r.number(low)?));
        }
        2 => {
            tell(Value::Parts);
            let parts = &WORDS[at + 1..at + 1 + 2 * low as usize];
            let optional = parts.iter().step_by(2).filter(|p| *p >> 15 == 1).count() as u32;
            if optional > 64 {
                return Err(Malformed);
            }
            let present = r.number(optional)?;
            let mut left = optional;
            for p in parts.chunks_exact(2) {
                let mut there = true;
                if p[0] >> 15 == 1 {
                    left -= 1;
                    there = present >> left & 1 == 1;
                }
                if there {
                    part(r, p[0] & 0x7fff, p[1], 0, found)?;
                }
            }
            r.skip_extensions(open)?;
        }
        3 => {
            tell(Value::Parts);
            if open {
                return Err(Malformed);
            }
            let i = r.number(low.next_power_of_two().ilog2())? as usize;
            let p = WORDS[at + 1..at + 1 + 2 * low as usize].get(2 * i..2 * i + 2).ok_or(Malformed)?;
            part(r, p[0], p[1], i as u64, found)?;
        }
        4 => {
            if open {
                return Err(Malformed);
            }
            let count = r.number(low)? + WORDS[at + 1] as u64;
            for _ in 0..count {
                part(r, WORDS[at + 2], WORDS[at + 3], 0, found)?;
            }
        }
        5 => {
            let length = if r.flag()? {
                if r.flag()? {
                    return Err(Malformed);
                }
                r.number(14)?
            } else {
                r.number(7)?
            } as usize;
            let start = r.clone();
            r.jump(8 * length)?;
            tell(Value::Bytes(start, length));
        }
        6 => {
            let bits = r.number(low)? as usize + WORDS[at + 1] as usize;
            r.jump(bits)?;
        }
        7 => r.jump(low as usize)?,
        _ => return Err(Malformed),
    }
    Ok(())
}
