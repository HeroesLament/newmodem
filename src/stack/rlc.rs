//! Radio link control with acknowledgements, TS 38.322: cuts messages to the
//! size of the blocks there are, and sends again what got lost.

use super::bits::{Malformed, Reader, Writer};
use super::packet::Packet;

/// Messages that may be on their way at once.
const WINDOW: usize = 4;
/// Slots without an answer after which the last message is sent again.
const PATIENCE: u64 = 45;

/// Missing messages named in one report. The cell sends them again, and the
/// next report names more.
const NAMED: u32 = 4;
/// Bytes of a report with all of them.
const LONGEST_REPORT: usize = 3 + 3 * NAMED as usize + 4;
/// Stands for the end of a message.
const TO_THE_END: u16 = 0xffff;

/// One end of a link.
#[derive(Debug)]
pub struct Link {
    /// Bits of the numbers of messages, 12 or 18.
    width: u32,
    out: Out,
    into: In,
}

#[derive(Debug)]
struct Out {
    /// Number of the oldest message not acknowledged, whose place is
    /// `first % WINDOW`.
    first: u32,
    /// Number for the next new message.
    next: u32,
    messages: [Packet; WINDOW],
    /// What is to be sent next: a message and a place in it.
    at: (u32, usize),
    /// When an answer was asked for.
    asked: Option<u64>,
}

#[derive(Debug)]
struct In {
    /// The message being put together, and how much of it is there.
    number: u32,
    message: Packet,
    /// Something after that has arrived, so that there is a gap: up to which
    /// byte of the same message (none for its end) if it is only there.
    gap: Option<Option<u16>>,
    /// Number after the highest message of which anything arrived after a gap.
    seen: u32,
    /// The cell wants to know what has arrived, or should.
    report: bool,
}

impl Link {
    /// A new link whose numbers have `width` bits.
    pub fn new(width: u32) -> Self {
        Self {
            width,
            out: Out {
                first: 0,
                next: 0,
                messages: core::array::from_fn(|_| Packet::new()),
                at: (0, 0),
                asked: None,
            },
            into: In { number: 0, message: Packet::new(), gap: None, seen: 0, report: false },
        }
    }

    /// Starts again, as in a new cell. With `keep`, messages that the other
    /// end has not said it has are sent once more, from their beginning.
    pub fn again(&mut self, keep: bool) {
        let mut new = Self::new(self.width);
        if keep {
            for n in self.out.first..self.out.next {
                new.send(&self.out.messages[n as usize % WINDOW]);
            }
        }
        *self = new;
    }

    /// Takes a message to be sent. False if too many are waiting.
    pub fn send(&mut self, message: &[u8]) -> bool {
        let out = &mut self.out;
        if (out.next - out.first) as usize == WINDOW {
            return false;
        }
        out.messages[out.next as usize % WINDOW] = Packet::from(message);
        out.next += 1;
        true
    }

    /// Bytes that are waiting, headers not counted.
    pub fn waiting(&self, now: u64) -> usize {
        let out = &self.out;
        let (number, from) = out.at;
        let messages = (number..out.next).map(|n| out.messages[n as usize % WINDOW].len()).sum::<usize>();
        let again = out.asked.is_some_and(|t| now > t + PATIENCE) && number == out.next;
        let again = if again { out.messages[out.first as usize % WINDOW].len() } else { 0 };
        messages - from.min(messages) + again + if self.into.report { LONGEST_REPORT } else { 0 }
    }

    fn header(&self) -> usize {
        if self.width == 12 { 2 } else { 3 }
    }

    /// Writes the next part, of at most `room` bytes, to `to`. False if there
    /// is nothing to send, or too little room.
    pub fn next(&mut self, now: u64, room: usize, to: &mut Packet) -> bool {
        to.clear();
        if self.into.report && room >= 3 {
            self.into.report = false;
            *to = self.into.status(self.width, room >= LONGEST_REPORT);
            return true;
        }
        let header = self.header();
        let out = &mut self.out;
        if out.at.0 == out.next && out.first != out.next && out.asked.is_some_and(|t| now > t + PATIENCE) {
            out.at = (out.first, 0);
        }
        let (number, from) = out.at;
        let place = if from > 0 { 2 } else { 0 };
        if number == out.next || room <= header + place {
            return false;
        }
        let message = &out.messages[number as usize % WINDOW];
        let left = message.len() - from;
        let length = left.min(room - header - place);
        let last = length == left;
        let part = match (from, last) {
            (0, true) => 0,
            (0, false) => 1,
            (_, true) => 2,
            _ => 3u32,
        };
        // Ask for an answer with the last thing there is to say.
        let ask = last && number + 1 == out.next;
        let word = (1 << 31 | (ask as u32) << 30 | part << 28) | number << (8 * (4 - header as u32));
        to.add(&word.to_be_bytes()[..header]);
        if from > 0 {
            to.add(&(from as u16).to_be_bytes());
        }
        to.add(&message[from..from + length]);
        out.at = if last { (number + 1, 0) } else { (number, from + length) };
        if ask {
            out.asked = Some(now);
        }
        true
    }

    /// Takes a part from the cell. Returns a message that is complete with it.
    pub fn receive(&mut self, part: &[u8]) -> Option<Packet> {
        let &[a, b, c, ..] = part else { return None };
        let start = u32::from_be_bytes([0, a, b, c]);
        let mask = (1 << self.width) - 1;
        if a >> 7 == 0 {
            // One that cannot be read tells nothing.
            let _ = self.status(part);
            return None;
        }
        let header = self.header();
        let number = start >> (8 * (3 - header)) & mask;
        let (first, last) = (a >> 4 & 2 == 0, a >> 4 & 1 == 0);
        self.into.report |= a >> 6 & 1 == 1;
        let body = part.get(header..)?;
        let (from, body) = if first {
            (0, body)
        } else {
            let (from, body) = body.split_first_chunk::<2>()?;
            (u16::from_be_bytes(*from) as usize, body)
        };
        let into = &mut self.into;
        let ahead = number.wrapping_sub(into.number) & mask;
        if ahead > mask / 2 {
            // All of it was there already.
            return None;
        }
        if ahead > 0 || from > into.message.len() {
            // Something before it is missing. It is asked for, and then this
            // comes again as well.
            let seen = into.number + ahead + 1;
            let within = (ahead == 0 && !last).then_some((from + body.len()) as u16 - 1);
            let gap = match into.gap {
                // The whole message is missing something, or only a part.
                Some(None) => None,
                Some(Some(end)) => within.map(|w| w.max(end)),
                None => within,
            };
            // Tell the cell at once, but only once for each.
            into.report |= into.gap.is_none() || seen > into.seen;
            into.seen = into.seen.max(seen);
            into.gap = Some(gap);
            return None;
        }
        let known = into.message.len() - from;
        into.message.add(body.get(known..).unwrap_or(&[]));
        if into.seen == into.number + 1 && matches!(into.gap, Some(Some(end)) if into.message.len() > end as usize) {
            into.gap = None;
        }
        if !last {
            return None;
        }
        into.number += 1;
        if into.seen <= into.number {
            into.gap = None;
        } else {
            into.gap = Some(None);
        }
        Some(core::mem::take(&mut into.message))
    }

    /// Reads what the cell has and what it misses (section 6.2.2.5).
    fn status(&mut self, part: &[u8]) -> Result<(), Malformed> {
        let mut r = Reader::new(part);
        // Only one kind of these is defined.
        if r.number(4)? != 0 {
            return Err(Malformed);
        }
        let number = r.number(self.width)? as u32;
        let mut more = r.flag()?;
        r.jump(if self.width == 12 { 7 } else { 1 })?;
        // The first thing missing: how far that message is from the oldest
        // one kept, and the place in it.
        let mask = (1 << self.width) - 1;
        let first = self.out.first;
        let distance = |number: u32| number.wrapping_sub(first) & mask;
        let mut missing = (distance(number), 0);
        let mut named = false;
        while more {
            let number = r.number(self.width)? as u32;
            let [again, places, range] = r.flags()?;
            r.jump(if self.width == 12 { 1 } else { 3 })?;
            let from = if places { r.number(32)? >> 16 } else { 0 } as usize;
            r.skip(range, 8)?;
            let this = (distance(number), from);
            if this < missing {
                (missing, named) = (this, true);
            }
            more = again;
        }
        self.report(missing, named);
        Ok(())
    }

    /// The cell has everything before byte `place` of the message `got` after
    /// the oldest. It has `named` that as missing, or not seen it yet.
    fn report(&mut self, (got, place): (u32, usize), named: bool) {
        let out = &mut self.out;
        if got > out.next - out.first {
            return;
        }
        out.first += got;
        out.asked = None;
        let message = &out.messages[out.first as usize % WINDOW];
        let place = if place < message.len() { place } else { 0 };
        // Either it misses something, or it heard the question and not all
        // there is.
        let again = named || out.at.0 == out.next && out.first != out.next;
        if out.at.0 < out.first || again && out.first != out.next {
            out.at = (out.first, if again { place } else { 0 });
        }
    }
}

impl In {
    /// A report for the cell: what has arrived and, if there is `room`, what
    /// has not.
    fn status(&self, width: u32, room: bool) -> Packet {
        let mut w = Writer::default();
        let spare = if width == 12 { (7, 1) } else { (1, 3) };
        let missing = if room && self.gap.is_some() { self.number..self.seen.min(self.number + NAMED) } else { 0..0 };
        // All before this number has arrived, or is named below.
        let end = if missing.is_empty() { self.number } else { missing.end };
        w.number(0, 4).number(end as u64, width);
        w.number(!missing.is_empty() as u64, 1).number(0, spare.0);
        for number in missing.clone() {
            // Of the first, a part may be there. Of the last, something is,
            // but it was not kept.
            let within = if number == self.number { self.gap.flatten() } else { None };
            let part = number == self.number && (!self.message.is_empty() || within.is_some());
            w.number(number as u64, width).number((number + 1 < missing.end) as u64, 1);
            w.number(part as u64, 1).number(0, 1 + spare.1);
            if part {
                w.number(self.message.len() as u64, 16).number(within.unwrap_or(TO_THE_END) as u64, 16);
            }
        }
        w.finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages_arrive_whatever_the_size_of_blocks() {
        for width in [12, 18] {
            let (mut a, mut b) = (Link::new(width), Link::new(width));
            let mut part = Packet::new();
            let mut got = Vec::new();
            let mut sent = 0u32;
            for now in 0..4000 {
                let message: Vec<u8> = (0..20 + sent * 37 % 300).map(|i| (i + sent) as u8).collect();
                if sent < 60 && a.send(&message) {
                    sent += 1;
                }
                let lost = now % 7 == 3;
                if a.next(now, 11 + now as usize % 90, &mut part) && !lost {
                    got.extend(b.receive(&part));
                }
                if b.next(now, 40, &mut part) && !lost {
                    assert!(a.receive(&part).is_none());
                }
            }
            assert_eq!((got.len(), a.waiting(4000)), (60, 0));
            for (n, m) in got.iter().enumerate() {
                let n = n as u32;
                assert!(m.iter().copied().eq((0..20 + n * 37 % 300).map(|i| (i + n) as u8)), "{width} {n}");
            }
        }
    }
    /// What is missing is named, in the format of the standard.
    #[test]
    fn reports_name_what_is_missing() {
        let mut phone = Link::new(12);
        // Numbers 0 whole, 1 its first 3 bytes, 2 lost, 3 whole.
        assert!(phone.receive(&[0x80, 0, 1, 2]).is_some());
        assert!(phone.receive(&[0x90, 1, 1, 2, 3]).is_none());
        assert!(phone.receive(&[0xc0, 3, 1, 2]).is_none());
        let mut part = Packet::new();
        assert!(phone.next(0, 40, &mut part));
        // Up to 4, but for 1 from byte 3 to its end, 2 and 3.
        assert_eq!(part[..], [0, 4, 0x80, 0, 0x1c, 0, 3, 0xff, 0xff, 0, 0x28, 0, 0x30]);
        // With little room only what is there for certain.
        phone.into.report = true;
        assert!(phone.next(0, 4, &mut part));
        assert_eq!(part[..], [0, 1, 0]);
    }

    /// The cell has 2 of 3 messages, and says so. The first must not be lost.
    #[test]
    fn what_the_cell_misses_is_sent_again() {
        for (width, status) in [(12, &[0, 3, 0x80, 0, 0x10][..]), (18, &[0, 0, 0x0e, 0, 0, 0x40][..])] {
            let mut phone = Link::new(width);
            let mut part = Packet::new();
            (0..3).for_each(|i| assert!(phone.send(&[i; 20])));
            (0..3).for_each(|_| assert!(phone.next(0, 40, &mut part)));
            assert!(phone.receive(status).is_none());
            assert!(phone.next(1, 40, &mut part), "{width}");
            assert_eq!(part[part.len() - 20..], [1; 20], "{width}");
        }
    }
}
