//! How a cell wants to be called: the settings all phones share, TS 38.331
//! section 6.3.2 (`ServingCellConfigCommonSIB` and what it is made of).

use super::bits::{Malformed, Reader};
use crate::phy::grid::{start_and_length, Span};
use crate::phy::prach::Occasions;
use crate::phy::MAX_BLOCKS;

/// Times to choose from for one kind of block.
const TIMES: usize = 16;

/// What a phone has to know before it can call a cell.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Access {
    /// When and where the cell listens for preambles.
    pub occasions: Occasions,
    /// Preambles a phone may choose from.
    pub preambles: u8,
    /// Preambles to send before giving up.
    pub attempts: u8,
    /// Slots in which the answer to a preamble may come.
    pub window: u8,
    /// Slots in which the cell may settle which phone it talks to.
    pub contention: u8,
    /// Symbols of downlink blocks, for each row of the table.
    pub downlink: [Option<Span>; TIMES],
    /// Symbols of uplink blocks, and slots from the permission to the block.
    pub uplink: [Option<(Span, u8)>; TIMES],
    /// Set of resources for answers on the uplink control channel.
    pub resources: u8,
    /// Identity for that channel, if not that of the cell.
    pub hopping_id: Option<u16>,
    /// Samples at the narrow rate by which everything is sent early, however
    /// near the cell is.
    pub advance: u16,
    /// Who sends when.
    pub turns: Turns,
    /// Resource blocks of the channel, both ways: the carrier, which the first
    /// part of the bandwidth covers whole.
    pub blocks: usize,
}

impl Access {
    /// [`advance`](Self::advance) in samples of `wave`.
    pub fn advance_in(&self, wave: crate::phy::Waveform) -> i64 {
        let narrow = crate::phy::Waveform::NARROW.sample_rate_hz() as i64;
        self.advance as i64 * wave.sample_rate_hz() as i64 / narrow
    }
}

/// How down and uplink take turns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Turns {
    /// Slots after which it starts again.
    pub period: u8,
    /// Slots for the downlink at the start.
    pub down: u8,
    /// Symbols for the downlink in the slot after them.
    pub symbols: u8,
}

impl Turns {
    /// Symbols the cell may send in slot `number`.
    pub fn downlink_symbols(&self, number: u64) -> usize {
        match (number % self.period as u64).cmp(&(self.down as u64)) {
            core::cmp::Ordering::Less => 14,
            core::cmp::Ordering::Equal => self.symbols as usize,
            core::cmp::Ordering::Greater => 0,
        }
    }
}

impl Access {
    /// Reads the settings.
    ///
    /// # Errors
    /// Fails if they are broken, or of a kind version 1 does not know.
    pub(super) fn read(r: &mut Reader<'_>) -> Result<Self, Malformed> {
        // What comes after the last part needed is not read.
        let [_, has_uplink, has_second_uplink, has_advance, has_turns] = r.flags()?;
        if !has_uplink || has_second_uplink || !has_turns {
            return Err(Malformed);
        }
        let (downlink, blocks) = downlink(r)?;

        // Frequencies of the uplink.
        let [extended, bands_listed, has_point, has_power, shifted] = r.flags()?;
        if bands_listed {
            bands(r)?;
        }
        r.skip(has_point, 22)?;
        if carriers(r)? != blocks {
            return Err(Malformed);
        }
        r.skip(has_power, 6)?;
        r.skip_extensions(extended)?;
        // Its first part.
        let [extended, has_access, has_data, has_control] = r.flags()?;
        if shifted || !has_access || !has_data || !has_control {
            return Err(Malformed);
        }
        bandwidth(r, blocks)?;
        setup(r)?;
        let (occasions, preambles, attempts, window, contention) = random_access(r)?;
        setup(r)?;
        let uplink = data(r)?;
        setup(r)?;
        let (resources, hopping_id) = control(r)?;
        r.skip_extensions(extended)?;
        // How long timing stays good.
        r.skip(true, 3)?;

        // In units of 256 at this sample rate.
        let advance = match r.optional(has_advance, 2)? {
            Some(0) => 0,
            Some(1) | None => 25_600 / 256,
            Some(2) => 39_936 / 256,
            Some(_) => return Err(Malformed),
        };
        let groups = r.flag()?;
        r.skip(true, 8)?;
        r.skip(groups, 8)?;
        r.skip(true, 3)?;
        Ok(Self {
            occasions,
            preambles,
            attempts,
            window,
            contention,
            downlink,
            uplink,
            resources,
            hopping_id,
            advance,
            turns: turns(r)?,
            blocks,
        })
    }
}

/// Passes the mark between settings and their removal.
fn setup(r: &mut Reader<'_>) -> Result<(), Malformed> {
    if r.flag()? {
        Ok(())
    } else {
        Err(Malformed)
    }
}

fn downlink(r: &mut Reader<'_>) -> Result<([Option<Span>; TIMES], usize), Malformed> {
    let outer = r.flag()?;
    bands(r)?;
    r.skip(true, 12)?;
    let blocks = carriers(r)?;

    let [extended, has_control, has_data] = r.flags()?;
    bandwidth(r, blocks)?;
    if has_control {
        setup(r)?;
        search_spaces(r)?;
    }
    let mut times = [None; TIMES];
    if has_data {
        setup(r)?;
        let [extended, listed] = r.flags()?;
        if listed {
            let count = r.number(4)? as usize + 1;
            for time in &mut times[..count] {
                let later = r.flag()?;
                // Blocks in a later slot than their announcement are left out.
                let delay = r.optional(later, 6)?.unwrap_or(0);
                let short = r.flag()?;
                let span = Span::new(r.number(7)? as usize);
                *time = span.filter(|_| delay == 0 && !short);
            }
        }
        r.skip_extensions(extended)?;
    }
    r.skip_extensions(extended)?;

    // Changes of system information.
    let extended = r.flag()?;
    r.skip(true, 2)?;
    r.skip_extensions(extended)?;
    // Paging.
    let [extended, listed] = r.flags()?;
    r.skip(true, 2)?;
    let width = r.number(3)? as u32;
    if width > 4 {
        return Err(Malformed);
    }
    r.skip(true, width)?;
    r.skip(true, 2)?;
    if listed {
        let width = 8 + r.number(3)? as u32;
        let count = r.number(2)? as u32 + 1;
        (0..count).try_for_each(|_| r.skip(true, width))?;
    }
    r.skip_extensions(extended)?;
    r.skip_extensions(outer)?;
    Ok((times, blocks))
}

fn bands(r: &mut Reader<'_>) -> Result<(), Malformed> {
    for _ in 0..=r.number(3)? {
        let [numbered, limited] = r.flags()?;
        r.skip(numbered, 10)?;
        if limited {
            for _ in 0..=r.number(3)? {
                let has_power = r.flag()?;
                r.skip(has_power, 6)?;
                r.skip(true, 3)?;
            }
        }
    }
    Ok(())
}

/// Resource blocks of the carrier at 15 kHz, if it starts at point A and the
/// build has room for it.
fn carriers(r: &mut Reader<'_>) -> Result<usize, Malformed> {
    let mut fits = None;
    for _ in 0..=r.number(3)? {
        let extended = r.flag()?;
        let (offset, spacing, blocks) = (r.number(12)?, r.number(3)?, r.number(9)? + 1);
        if offset == 0 && spacing == 0 && blocks as usize <= MAX_BLOCKS {
            fits = Some(blocks as usize);
        }
        r.skip_extensions(extended)?;
    }
    fits.ok_or(Malformed)
}

/// Checks that the first part of the bandwidth is the whole carrier of
/// `blocks`.
fn bandwidth(r: &mut Reader<'_>, blocks: usize) -> Result<(), Malformed> {
    let long_prefix = r.flag()?;
    let (place, spacing) = (r.number(16)?, r.number(3)?);
    // Start and length among 275 blocks (TS 38.214, section 5.1.2.2.2).
    let whole = start_and_length(place as usize, 275) == Some((0, blocks));
    if !long_prefix && whole && spacing == 0 {
        Ok(())
    } else {
        Err(Malformed)
    }
}

/// Checks that calls are announced where SIB1 was, in every slot.
fn search_spaces(r: &mut Reader<'_>) -> Result<(), Malformed> {
    let [extended, has_region, has_other_region, has_first, listed, system, other, paging, access] = r.flags()?;
    r.skip(has_region, 4)?;
    if has_other_region {
        return Err(Malformed);
    }
    r.skip(has_first, 4)?;
    let mut usable = 0u64;
    if listed {
        for _ in 0..=r.number(2)? {
            let (id, good) = search_space(r)?;
            usable |= (good as u64) << id;
        }
    }
    r.skip(system, 6)?;
    r.skip(other, 6)?;
    r.skip(paging, 6)?;
    let id = r.optional(access, 6)?;
    r.skip_extensions(extended)?;
    if id.is_some_and(|id| usable >> id & 1 == 1) {
        Ok(())
    } else {
        Err(Malformed)
    }
}

fn search_space(r: &mut Reader<'_>) -> Result<(u64, bool), Malformed> {
    let [has_region, has_times, has_duration, has_symbols, has_places, has_kind] = r.flags()?;
    let id = r.number(6)?;
    let region = r.optional(has_region, 4)?;
    let mut every_slot = false;
    if has_times {
        const WIDTHS: [u32; 16] = [0, 1, 2, 3, 3, 4, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0];
        let row = r.number(4)? as usize;
        every_slot = row == 0;
        r.skip(true, WIDTHS[row])?;
    }
    r.skip(has_duration, 12)?;
    let symbols = r.optional(has_symbols, 14)?;
    r.skip(has_places, 15)?;
    let mut common = false;
    if has_kind {
        common = !r.flag()?;
        if common {
            let [basic, formats, gaps, power, sounding] = r.flags()?;
            // Nothing but the basic messages, or it gets long.
            if formats || gaps || power || sounding {
                return Err(Malformed);
            }
            if basic {
                let extended = r.flag()?;
                r.skip_extensions(extended)?;
            }
        } else {
            let extended = r.flag()?;
            r.skip(true, 1)?;
            r.skip_extensions(extended)?;
        }
    }
    let start_of_slot = symbols.is_none_or(|s| s == 1 << 13);
    Ok((id, region == Some(0) && every_slot && start_of_slot && common))
}

fn random_access(r: &mut Reader<'_>) -> Result<(Occasions, u8, u8, u8, u8), Malformed> {
    let [extended, limited, shared, grouped, has_level, has_second_level, has_spacing, precoded] = r.flags()?;
    let inner = r.flag()?;
    let (times, parallel) = (r.number(8)? as u8, r.number(2)?);
    let first_block = r.number(9)? as u16;
    let shifts = r.number(4)? as u8;
    // Level at which the cell wants to hear it.
    r.skip(true, 8)?;
    let attempts = [3, 4, 5, 6, 7, 8, 10, 20, 50, 100, 200].get(r.number(4)? as usize).copied();
    r.skip(true, 2)?;
    let window = [1, 2, 4, 8, 10, 20, 40, 80][r.number(3)? as usize];
    r.skip_extensions(inner)?;

    let total = r.optional(limited, 6)?.map_or(64, |n| n as u8 + 1);
    let mut preambles = total;
    if shared {
        // Occasions per synchronisation block, and preambles for each.
        preambles = match r.number(3)? {
            0..=3 => 4 * (r.number(4)? as u8 + 1),
            // Several blocks share an occasion: only the first is known here.
            4 => 4 * (r.number(3)? as u8 + 1),
            5 => r.number(4)? as u8 + 1,
            6 => r.number(3)? as u8 + 1,
            _ => r.number(2)? as u8 + 1,
        };
    }
    if grouped {
        r.skip(true, 7)?;
        // The first group is for short messages, such as ours.
        preambles = preambles.min(r.number(6)? as u8 + 1);
    }
    let contention = 8 * (r.number(3)? as u8 + 1);
    r.skip(has_level, 7)?;
    r.skip(has_second_level, 7)?;
    let short = r.flag()?;
    let root = r.number(if short { 8 } else { 10 })? as u16;
    r.skip(has_spacing, 3)?;
    let restricted = r.number(2)? != 0;
    r.skip_extensions(extended)?;
    if parallel != 0 || short || restricted || precoded {
        return Err(Malformed);
    }
    let occasions = Occasions::new(times, first_block, root, shifts).ok_or(Malformed)?;
    Ok((occasions, preambles.min(total), attempts.ok_or(Malformed)?, window, contention))
}

type UplinkTimes = [Option<(Span, u8)>; TIMES];

fn data(r: &mut Reader<'_>) -> Result<UplinkTimes, Malformed> {
    let [extended, _hopping, listed, has_step, has_level] = r.flags()?;
    let mut times = [None; TIMES];
    if listed {
        let count = r.number(4)? as usize + 1;
        for time in &mut times[..count] {
            let has_delay = r.flag()?;
            // Left out, it is 1 at this spacing.
            let delay = r.optional(has_delay, 6)?.unwrap_or(1) as u8;
            let short = r.flag()?;
            let span = Span::new(r.number(7)? as usize);
            *time = span.filter(|_| !short).map(|s| (s, delay));
        }
    }
    r.skip(has_step, 3)?;
    r.skip(has_level, 8)?;
    r.skip_extensions(extended)?;
    Ok(times)
}

fn control(r: &mut Reader<'_>) -> Result<(u8, Option<u16>), Malformed> {
    let [extended, has_set, has_id, has_level] = r.flags()?;
    let set = r.optional(has_set, 4)?.ok_or(Malformed)? as u8;
    let hopping = r.number(2)?;
    let id = r.optional(has_id, 10)?.map(|id| id as u16);
    r.skip(has_level, 8)?;
    r.skip_extensions(extended)?;
    // Sequences that change from slot to slot are not known here.
    if hopping == 0 {
        Ok((set, id))
    } else {
        Err(Malformed)
    }
}

fn turns(r: &mut Reader<'_>) -> Result<Turns, Malformed> {
    let [_, second] = r.flags()?;
    let spacing = r.number(3)?;
    let _extended = r.flag()?;
    let period = [0, 0, 1, 0, 2, 0, 5, 10][r.number(3)? as usize];
    let (down, symbols) = (r.number(9)?, r.number(4)? as u8);
    if second || spacing != 0 || period == 0 || down > period as u64 {
        return Err(Malformed);
    }
    Ok(Turns { period, down: down as u8, symbols })
}
