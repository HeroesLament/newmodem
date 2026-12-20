//! Replay the OCUDU fixtures, then loop the UE's PUSCH samples back through
//! newmodem's receiver. Only the cell side of the exchange is simulated.
use iron5g_interop::{air::AirNas, provision};
use nrwave::{
    phy::{
        grid::{Slot, Span, Tuning, RECORDING},
        ldpc::{Decoder, Kept, Redundancy},
        pdcch::{Announcement, Permission, Region, Rnti},
        pdsch::{Block, BYTES_MAX},
        pusch::{Acks, Encoder, Grant, Sender},
        search::Search,
        uplink::Modulator,
        Aligned, EARLY,
    },
    radio::Sample,
    stack::{
        mac::{parts, Part},
        nas::{Sim, State},
        rrc::Reply,
        sib1::Sib1,
    },
    ue::{
        session::{Event, Session},
        Link, Receiver,
    },
};
use sw_nr::{
    core5g::Core,
    kdf5g::{k_as, AsKeyType},
    milenage::derive_opc,
    ngap::encode_plmn,
    pdcp::PdcpSecurity,
    rrc_dcch::{decode_ul_dcch, encode_dl_dcch, DlDcch, UlDcch},
    srb1_bearer::{encode_dcch_mac_pdu, Srb1Bearer},
};

const TUNING: Tuning = Tuning::new(2_489_000_000, 0);

fn samples(data: &[u8]) -> Vec<Sample> {
    data.as_chunks::<4>()
        .0
        .iter()
        .map(|&[a, b, c, d]| Sample::new(i16::from_le_bytes([a, b]), i16::from_le_bytes([c, d])))
        .collect()
}

fn loopback(message: &[u8], grant: &Grant, sender: &Sender, region: &Region) -> Vec<u8> {
    let mut burst = Box::new(Aligned([Sample::ZERO; RECORDING + EARLY]));
    let mut modulator = Modulator::new(&mut burst.0[EARLY..], TUNING);
    let mut encoder = Box::new(Encoder::new());
    assert!(encoder.write(message, grant, 7, sender, Acks::NONE, &mut modulator));
    let mut grid = Box::new(Slot::ZERO);
    grid.load(burst.0[..RECORDING].try_into().unwrap(), 0..14, TUNING);
    let place = Announcement {
        first_block: grant.first_block,
        blocks: grant.blocks,
        time: 0,
        spread: false,
        rate: grant.rate,
        version: 0,
    };
    let block = Block::new(place, region, grant.span).unwrap();
    let mut result = [0; BYTES_MAX];
    let mut decoder = Box::new(Decoder::new());
    assert!(block.receive(&grid, 7, region, sender.rnti, &mut decoder, &mut Kept::new(), &mut result).is_some());
    assert_eq!(&result[..block.bytes()], message);
    result[..block.bytes()].to_vec()
}

fn check() {
    let cell = Search::new(-10).in_recording(&samples(include_bytes!("../../../bench/esp32s3/cell.iq"))).unwrap();
    let region = Region::new(&cell, -10).unwrap();
    let mut slot = samples(include_bytes!("../../../tests/data/sib1_slot.iq"));
    slot.resize(RECORDING, Sample::ZERO);
    let mut receiver = Box::new(Receiver::new());
    let msg = receiver.in_recording(slot.as_slice().try_into().unwrap(), 1, &region, TUNING).unwrap();
    let sib = Sib1::parse(msg.bytes()).unwrap();
    assert_eq!(sib.plmn.to_string(), "999-70");
    let access = sib.access.unwrap();
    let setup = include_str!("../../../tests/data/rrc_setup.hex").trim();
    let setup: Vec<_> =
        (0..setup.len()).step_by(2).map(|i| u8::from_str_radix(&setup[i..i + 2], 16).unwrap()).collect();
    let Some(Reply::Setup(tx)) = Reply::parse(&setup) else { panic!("expected RRCSetup") };
    let key = [0x46; 16];
    let sim = Sim::new("999700000000001", key, derive_opc(&key, &[0xcd; 16])).unwrap();
    let (subscriber, id) = provision(&sim).unwrap();
    let mut core = Core::new("999", "70", encode_plmn(id.mcc, &id.mnc).unwrap(), "192.0.2.1:2152".parse().unwrap());
    core.provision(subscriber, 0);
    let sender = Sender { rnti: Rnti(0x4601), pci: cell.pci, dmrs_position: cell.broadcast.mib.dmrs_position };
    let link = Link { region: &region, access: &access };
    let mut ue = Session::<AirNas>::with_network(&link, sender.rnti.0, 0, tx, &setup, sim).unwrap();
    let mut gnb = Srb1Bearer::new(false, 96);
    let mut security = None;
    let mut accept = None;
    let mut secure = false;
    let mut setup_seen = false;
    for slot in 1..=32 {
        let permission =
            Permission { blocks: 0, time: 0, rate: 3, new_data: slot % 2 == 1, version: 0, process: 0, power: 0 };
        let grant = Grant {
            first_block: 0,
            blocks: if slot % 2 == 1 { 12 } else { 16 },
            span: Span { start: 0, symbols: 14 },
            rate: permission.rate,
            version: Redundancy::FIRST,
        };
        let tb = ue.uplink_block(&permission, grant.bytes(), slot).unwrap();
        let decoded = loopback(tb, &grant, &sender, &region.own());
        let mut down = Vec::new();
        for part in parts(&decoded) {
            let Part::Other(1, rlc) = part else { continue };
            // Iron5G's SRB helper takes one MAC sub-PDU at a time.
            let (messages, acks) = gnb.receive(&encode_dcch_mac_pdu(rlc, decoded.len()).unwrap()).unwrap();
            down.extend(acks);
            for message in messages {
                let dl =
                    match decode_ul_dcch(&message).unwrap() {
                        UlDcch::SecurityModeComplete { transaction_id: 1 } => {
                            let mut keys: PdcpSecurity = security.take().unwrap();
                            keys.ciphering = 2;
                            gnb.set_security(keys);
                            secure = true;
                            DlDcch::DlInformationTransfer { transaction_id: 0, nas: accept.take().unwrap() }
                        }
                        other => {
                            let nas = match other {
                                UlDcch::RrcSetupComplete { nas, transaction_id, .. } => {
                                    assert_eq!(transaction_id, tx);
                                    setup_seen = true;
                                    nas
                                }
                                UlDcch::UlInformationTransfer { nas } => nas,
                                _ => panic!("unexpected response"),
                            };
                            let output = core.uplink_full(1, &nas, [slot as u8; 16]).unwrap();
                            let Some((1, nas)) = output.down.into_iter().next() else { continue };
                            // Once NAS security is active, establish AS security before
                            // forwarding Registration Accept on the protected SRB.
                            if output.events.iter().any(|e| {
                                matches!(e, sw_nr::nas_proc::amf_mm::AmfEvent::RegistrationAccepted { conn: 1 })
                            }) {
                                let k = core.k_gnb(1).unwrap();
                                let keys = PdcpSecurity {
                                    ciphering: 0,
                                    integrity: 2,
                                    k_enc: k_as(&k, AsKeyType::RrcEncryption, 2),
                                    k_int: k_as(&k, AsKeyType::RrcIntegrity, 2),
                                    rb_identity: 1,
                                };
                                gnb.set_security(keys.clone());
                                security = Some(keys);
                                accept = Some(nas);
                                DlDcch::SecurityModeCommand { transaction_id: 1, ciphering: 2, integrity: 2 }
                            } else {
                                DlDcch::DlInformationTransfer { transaction_id: 0, nas }
                            }
                        }
                    };
                down.extend(gnb.send(&encode_dl_dcch(&dl).unwrap().bytes).unwrap());
            }
        }
        for block in down {
            ue.downlink_block(&block, &mut |event| {
                if let Event::Network(state) = event {
                    println!("UE {state:?}")
                }
            });
        }
        if let State::Online(ip) = ue.state() {
            assert!(setup_seen && secure && core.registration_complete.contains(&1));
            assert_eq!(core.tunnels[&1].ue_address, std::net::IpAddr::from(ip));
            return;
        }
    }
    panic!("did not establish a session: {:?}, secure={secure}", ue.state());
}

fn main() {
    check();
    println!("PASS Iron5G UE: OCUDU replay, newmodem PUSCH loopback, secured SRB1 and IPv4 session");
    #[cfg(target_os = "linux")]
    if std::process::id() == 1 {
        loop {
            std::thread::park();
        }
    }
}

#[test]
fn on_air_stack() {
    check();
}
