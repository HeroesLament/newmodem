//! Iron5G UE for newmodem's borrowed-radio USB link. Each exchange advances
//! one simulated slot. The host owns the PHY, gNB and core.
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
pub mod air;
use alloc::vec;
use core::net::IpAddr;
use nrwave::{
    remote::{self, Line},
    stack::{nas::Sim, net},
};
use sw_nr::{
    aka::{Subscriber, Usim},
    kdf5g::serving_network_name,
    nas::InitialRegistrationIdentity,
    nas_session::PduSessionType,
    radio_if::{RadioItem, ITEM_HEADER_LEN},
    ue_modem::{ModemError, UeModem},
};

pub const START: u8 = b'I';
pub const SLOT: u8 = b'B';
pub const DONE: u8 = b'D';
pub const LIMIT: u32 = 4096;
const MAX_FRAME: usize = 4096;

#[derive(Debug)]
pub enum Error<E> {
    Line(E),
    NoCard,
    Frame,
    Modem(ModemError),
    Timeout,
    Echo,
}

/// The card format in nrwave uses three MCC digits and two MNC digits.
pub fn provision(sim: &Sim) -> Option<(Subscriber, InitialRegistrationIdentity)> {
    let digits = core::str::from_utf8(&sim.identity).ok()?;
    if !sim.identity.iter().all(u8::is_ascii_digit) {
        return None;
    }
    let d = sim.identity.map(|b| b - b'0');
    Some((
        Subscriber { supi: digits.into(), k: sim.key, opc: sim.operator },
        InitialRegistrationIdentity {
            mcc: [d[0], d[1], d[2]],
            mnc: d[3..5].to_vec(),
            routing_indicator: [0; 4],
            msin: d[5..].to_vec(),
        },
    ))
}

/// Little-endian length followed by one Iron5G radio item. Zero ends the slot.
pub fn put<L: Line>(io: &mut L, item: &RadioItem) -> Result<(), Error<L::Error>> {
    let frame = item.encode();
    if frame.len() > MAX_FRAME {
        return Err(Error::Frame);
    }
    io.write(&(frame.len() as u16).to_le_bytes()).map_err(Error::Line)?;
    io.write(&frame).map_err(Error::Line)
}

pub fn get<L: Line>(io: &mut L) -> Result<Option<RadioItem>, Error<L::Error>> {
    let mut size = [0; 2];
    io.read(&mut size).map_err(Error::Line)?;
    match u16::from_le_bytes(size) as usize {
        0 => Ok(None),
        n @ ITEM_HEADER_LEN..=MAX_FRAME => {
            let mut buf = vec![0; n];
            io.read(&mut buf).map_err(Error::Line)?;
            RadioItem::decode(&buf).map(Some).ok_or(Error::Frame)
        }
        _ => Err(Error::Frame),
    }
}

/// Run one registration and ping with the board as UE. Only use simulated cards.
pub fn run<L: Line>(io: &mut L) -> Result<(), Error<L::Error>> {
    let (sim, peer) = remote::ask_for_card(io).map_err(Error::Line)?.ok_or(Error::NoCard)?;
    let (sub, id) = provision(&sim).ok_or(Error::NoCard)?;
    let name = serving_network_name(&sub.supi[..3], &sub.supi[3..5]);
    let mut size = [0; 2];
    io.read(&mut size).map_err(Error::Line)?;
    let bytes = u16::from_le_bytes(size) as usize;
    if !(16..=MAX_FRAME - ITEM_HEADER_LEN).contains(&bytes) {
        return Err(Error::Frame);
    }
    let mut ue = UeModem::new(id, Usim::new(sub, 0, &name), bytes, PduSessionType::Ipv4);
    // Repeatable random-access choices for this isolated simulated cell.
    let mut seed = 1u32;
    ue.set_entropy(move || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed
    });
    ue.start().map_err(Error::Modem)?;
    let mut sent = false;
    for slot in 1..=LIMIT {
        ue.tick(slot).map_err(Error::Modem)?;
        io.write(&[remote::MARK, SLOT]).map_err(Error::Line)?;
        while let Some(item) = ue.poll_ul_item() {
            put(io, &item)?;
        }
        io.write(&[0, 0]).map_err(Error::Line)?;
        while let Some(item) = get(io)? {
            ue.on_dl_item(&item).map_err(Error::Modem)?;
        }
        if let Some(IpAddr::V4(ip)) = ue.ue.address {
            if !sent && ue.drb_count() > 0 {
                sent = ue.send_ip(&net::ping(ip.octets(), peer, 1)).map_err(Error::Modem)?;
            }
            if let Some(reply) = ue.recv_ip() {
                if !sent
                    || reply.get(12..16) != Some(peer.as_slice())
                    || reply.get(16..20) != Some(ip.octets().as_slice())
                    || net::pong(&reply) != Some(1)
                {
                    return Err(Error::Echo);
                }
                return io.write(&[remote::MARK, DONE]).map_err(Error::Line);
            }
        }
    }
    Err(Error::Timeout)
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;
    use sw_nr::radio_if::ItemKind;

    #[derive(Default)]
    struct Buffer(Vec<u8>);

    impl Line for Buffer {
        type Error = ();
        fn read(&mut self, dest: &mut [u8]) -> Result<(), ()> {
            dest.copy_from_slice(self.0.get(..dest.len()).ok_or(())?);
            self.0.drain(..dest.len());
            Ok(())
        }
        fn write(&mut self, src: &[u8]) -> Result<(), ()> {
            self.0.extend_from_slice(src);
            Ok(())
        }
    }

    #[test]
    fn radio_items_preserve_boundaries() {
        let mut line = Buffer::default();
        let item = RadioItem::new(ItemKind::UlDcch, vec![0, remote::MARK, SLOT]).with_slot(42).with_rnti(19);
        put(&mut line, &item).unwrap();
        line.write(&[0, 0]).unwrap();
        assert_eq!(get(&mut line).unwrap(), Some(item));
        assert_eq!(get(&mut line).unwrap(), None);
    }

    #[test]
    fn reject_invalid_lengths_kinds_and_truncated_payloads() {
        for n in [1, ITEM_HEADER_LEN - 1, MAX_FRAME + 1] {
            let mut line = Buffer((n as u16).to_le_bytes().to_vec());
            assert!(matches!(get(&mut line), Err(Error::Frame)));
        }
        let mut line = Buffer((ITEM_HEADER_LEN as u16).to_le_bytes().to_vec());
        line.write(&[0; ITEM_HEADER_LEN]).unwrap();
        assert!(matches!(get(&mut line), Err(Error::Frame)));
        let mut line = Buffer((ITEM_HEADER_LEN as u16).to_le_bytes().to_vec());
        assert!(matches!(get(&mut line), Err(Error::Line(()))));
    }

    #[test]
    fn card_preserves_leading_zeroes() {
        let mut sim = Sim::new("001010000000001", [1; 16], [2; 16]).unwrap();
        let (sub, id) = provision(&sim).unwrap();
        assert_eq!(sub.supi, "001010000000001");
        assert_eq!(id.mcc, [0, 0, 1]);
        assert_eq!(id.mnc, [0, 1]);
        assert_eq!(id.msin, [0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
        sim.identity[3] = b'?';
        assert!(provision(&sim).is_none());
    }
}
