//! First system information message (SIB1), TS 38.331 section 6.2.2: whose
//! cell this is, and how to get in.

use core::fmt;

use super::access::Access;
use super::bits::{Malformed, Reader};

/// Network a cell belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plmn {
    /// Country, three digits.
    pub mcc: [u8; 3],
    /// Network, two or three digits; the third is `None` with two.
    pub mnc: ([u8; 2], Option<u8>),
}

impl fmt::Display for Plmn {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ([a, b, c], ([d, e], last)) = (self.mcc, self.mnc);
        write!(f, "{a}{b}{c}-{d}{e}")?;
        last.map_or(Ok(()), |l| write!(f, "{l}"))
    }
}

/// Whose cell this is, and how to get in.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Sib1 {
    /// The first network of the cell.
    pub plmn: Plmn,
    /// Tracking area, if the cell lets phones register.
    pub tracking_area: Option<u32>,
    /// Identity of the cell in the network, 36 bits.
    pub cell: u64,
    /// How to get in. `None` if the cell does it in a way this phone does not
    /// know.
    pub access: Option<Access>,
}

impl Sib1 {
    /// Reads the message.
    ///
    /// # Errors
    /// Fails if this is not a SIB1, or a broken one.
    pub fn parse(message: &[u8]) -> Result<Self, Malformed> {
        let mut r = Reader::new(message);
        // A message of the first kind, and of those the second.
        if r.flag()? || !r.flag()? {
            return Err(Malformed);
        }
        // Which of the eleven optional parts are there.
        let [selection, failure, scheduling, serving] = r.flags()?;
        r.skip(true, 7)?;
        if selection {
            let [offset, extra, quality, quality_offset] = [r.flag()?, r.flag()?, r.flag()?, r.flag()?];
            r.skip(true, 6)?;
            r.skip(offset, 3)?;
            r.skip(extra, 6)?;
            r.skip(quality, 5)?;
            r.skip(quality_offset, 3)?;
        }
        // Access: an extension mark, one optional part, then up to 12 groups
        // of networks, of which only the first is kept.
        let [access_extended, _] = r.flags()?;
        let groups = r.number(4)? + 1;
        let mut first = None;
        for _ in 0..groups {
            let group = group(&mut r)?;
            first.get_or_insert(group);
        }
        let (plmn, tracking_area, cell) = first.ok_or(Malformed)?;
        r.skip_extensions(access_extended)?;

        // A list of further system information would have to be read first.
        let access = if serving && !scheduling { access(&mut r, failure).ok() } else { None };
        Ok(Self { plmn, tracking_area, cell, access })
    }
}

fn access(r: &mut Reader<'_>, failure: bool) -> Result<Access, Malformed> {
    if failure {
        let offset = r.flag()?;
        r.skip(true, 5)?;
        r.skip(offset, 4)?;
    }
    Access::read(r)
}

/// One group of networks, with its tracking area and cell identity.
fn group(r: &mut Reader<'_>) -> Result<(Plmn, Option<u32>, u64), Malformed> {
    let [extended, has_area, has_ran_area] = r.flags()?;
    let networks = r.number(4)? + 1;
    let mut first = None;
    let mut country = None;
    for _ in 0..networks {
        if r.flag()? {
            country = Some([digit(r)?, digit(r)?, digit(r)?]);
        }
        let three = r.flag()?;
        let start = [digit(r)?, digit(r)?];
        let last = if three { Some(digit(r)?) } else { None };
        // Left out, the country is that of the network before.
        let plmn = Plmn { mcc: country.ok_or(Malformed)?, mnc: (start, last) };
        first.get_or_insert(plmn);
    }
    let area = r.optional(has_area, 24)?.map(|a| a as u32);
    r.skip(has_ran_area, 8)?;
    let cell = r.number(36)?;
    // Reserved for the operator or not.
    r.flag()?;
    r.skip_extensions(extended)?;
    Ok((first.ok_or(Malformed)?, area, cell))
}

fn digit(r: &mut Reader<'_>) -> Result<u8, Malformed> {
    match r.number(4)? {
        d @ 0..=9 => Ok(d as u8),
        _ => Err(Malformed),
    }
}
