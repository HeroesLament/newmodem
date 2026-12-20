//! Iron5G's UE network layer on newmodem's 15 kHz on-air access stratum.
use alloc::{boxed::Box, collections::VecDeque, vec::Vec};
use core::net::IpAddr;
use nrwave::stack::{
    nas::{Network, Sim, State},
    packet::{Packet, LONGEST},
};
use sw_nr::{
    aka::Usim,
    kdf5g::{nh, serving_network_name},
    nas_proc::{
        sm::PduState,
        ue_mm::{MmState, UeConfig},
    },
    ue_nas::UeNas,
};

/// Keep the UE state off the radio processor's stack. RRC and the data bearers
/// use the board's existing settings, HARQ timing and grant sizes.
pub struct AirNas {
    ue: Box<UeNas>,
    pending: VecDeque<Vec<u8>>,
    last_slot: Option<u64>,
    elapsed: u64,
    failed: bool,
}

impl AirNas {
    fn packet(&mut self, bytes: Vec<u8>) -> Option<Packet> {
        // Leave room for the RRC length, SRB1 PDCP header and MAC-I.
        if bytes.len() > LONGEST - 12 {
            self.failed = true;
            return None;
        }
        Some(Packet::from(&bytes))
    }
}

impl Network for AirNas {
    fn begin(sim: Sim) -> Option<(Self, Packet)> {
        let (sub, id) = super::provision(&sim)?;
        let name = serving_network_name(&sub.supi[..3], &sub.supi[3..5]);
        let mut cfg = UeConfig::new(id);
        // Match the board's NEA0/NEA2 and NIA2 support.
        cfg.sec_caps = [0xa0, 0x20];
        let mut ue = Box::new(UeNas::with_config(cfg, Usim::new(sub, 0, &name)));
        let first = ue.register().ok()?;
        let mut nas = Self { ue, pending: VecDeque::new(), last_slot: None, elapsed: 0, failed: false };
        let request = nas.packet(first)?;
        Some((nas, request))
    }

    fn state(&self) -> State {
        let mm = self.ue.mm_ref();
        if self.failed || matches!(mm.state, MmState::Null | MmState::Deregistered(_)) {
            return State::Refused(0);
        }
        // A security context alone does not mean Registration Accept arrived.
        if !mm.is_registered() {
            return State::Registering;
        }
        if let Some(session) = mm.sm.session(1) {
            match session.state {
                PduState::Active => {
                    if let Some(IpAddr::V4(ip)) = self.ue.address {
                        return State::Online(ip.octets());
                    }
                    return State::Refused(0);
                }
                PduState::Inactive => return State::Refused(session.last_cause),
                _ => {}
            }
        }
        State::Registered
    }

    fn cell_key(&self) -> Option<[u8; 32]> {
        self.ue.k_gnb()
    }

    fn hop(&self, last: &[u8; 32]) -> Option<[u8; 32]> {
        Some(nh(&self.ue.k_amf()?, last))
    }

    fn receive(&mut self, message: &[u8]) -> Option<Packet> {
        let Ok(reply) = self.ue.downlink(message) else {
            self.failed = true;
            return None;
        };
        self.pending.extend(self.ue.take_pending());
        self.packet(reply?)
    }

    fn connect(&mut self) -> Option<Packet> {
        let Ok(request) = self.ue.request_pdu_session() else {
            self.failed = true;
            return None;
        };
        self.packet(request)
    }

    fn tick(&mut self, slot: u64) {
        // The new cell can use a different slot origin after handover.
        if let Some(last) = self.last_slot.replace(slot) {
            self.elapsed += slot.checked_sub(last).unwrap_or(1);
        }
        self.pending.extend(self.ue.poll(self.elapsed));
    }

    fn pending(&mut self) -> Option<Packet> {
        let bytes = self.pending.pop_front()?;
        self.packet(bytes)
    }
}
