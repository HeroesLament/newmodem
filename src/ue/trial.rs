//! A first sign of life: gets on the network and pings an address.

use super::session::Event;
use crate::phone::{Connected, Error};
use crate::radio::Radio;
use crate::stack::nas::{Network, State};
use crate::stack::net;
use crate::ue::tally::{self, Count};

/// Pings sent.
pub const PINGS: u16 = 5;
/// Slots between them, and before the first.
const PAUSE: u64 = 40;

/// What there is to tell.
#[derive(Clone, Debug)]
#[allow(clippy::large_enum_variant)]
pub enum News {
    /// Something happened to the connection.
    Event(Event),
    /// The ping with this number came back after so many slots.
    Back(u16, u64),
    /// Five seconds have passed, whatever else has or has not happened.
    Tick,
}

/// Waits for an address and pings `there` every `pause` slots for as long as
/// the connection lasts, or `slots`. Tells `news` as [`run`] does, and returns
/// how many pings were sent, and how many came back.
///
/// # Errors
/// Passes on those of [`Connected::slot`].
pub fn stay<R: Radio, N: Network>(
    phone: &mut Connected<'_, R, N>,
    there: [u8; 4],
    slots: u64,
    pause: u64,
    news: &mut dyn FnMut(u64, News),
) -> Result<(u16, u16), Error<R::Error>> {
    /// Pings whose time of leaving is kept.
    const KEPT: usize = 16;
    let mut here = None;
    let (mut next, mut number, mut back) = (0, 0u16, 0u16);
    let mut sent = [0; KEPT];
    for time in 0..slots {
        let mut over = false;
        phone.slot(&mut |event| {
            match &event {
                Event::Network(State::Online(address)) => {
                    here = Some(*address);
                    next = time + pause;
                }
                Event::Network(State::Refused(_)) | Event::Released | Event::Lost => over = true,
                Event::Packet(p) => {
                    if let Some(i) = net::pong(p) {
                        back = back.wrapping_add(1);
                        tally::count(Count::Ponged);
                        return news(time, News::Back(i, time - sent[i as usize % KEPT]));
                    }
                }
                _ => {}
            }
            news(time, News::Event(event));
        })?;
        if over {
            break;
        }
        if time % 5_000 == 4_999 {
            news(time, News::Tick);
        }
        if let Some(here) = here.filter(|_| time >= next) {
            if phone.send(&net::ping(here, there, number)) {
                sent[number as usize % KEPT] = time;
                tally::count(Count::Pinged);
                number = number.wrapping_add(1);
            }
            next = time + pause;
        }
    }
    Ok((number, back))
}

/// Waits for an address and pings `there`. Stops when all pings are back, the
/// network ends it, or `slots` have passed. Tells `news` with the slots since
/// the start, and returns how many pings came back.
///
/// # Errors
/// Passes on those of [`Connected::slot`].
pub fn run<R: Radio, N: Network>(
    phone: &mut Connected<'_, R, N>,
    there: [u8; 4],
    slots: u64,
    news: &mut dyn FnMut(u64, News),
) -> Result<u16, Error<R::Error>> {
    let mut here = None;
    let (mut next, mut number, mut back) = (0, 0, 0);
    let mut sent = [0; PINGS as usize];
    for time in 0..slots {
        let mut over = false;
        phone.slot(&mut |event| {
            match &event {
                Event::Network(State::Online(address)) => {
                    here = Some(*address);
                    next = time + PAUSE;
                }
                Event::Network(State::Refused(_)) | Event::Released | Event::Lost => over = true,
                Event::Packet(p) => {
                    if let Some((i, &at)) = net::pong(p).and_then(|i| Some((i, sent.get(i as usize)?))) {
                        back += 1;
                        return news(time, News::Back(i, time - at));
                    }
                }
                _ => {}
            }
            news(time, News::Event(event));
        })?;
        if over || back == PINGS {
            break;
        }
        if let Some(here) = here.filter(|_| time >= next && number < PINGS) {
            if phone.send(&net::ping(here, there, number)) {
                sent[number as usize] = time;
                number += 1;
                next = time + PAUSE;
            }
        }
    }
    Ok(back)
}
