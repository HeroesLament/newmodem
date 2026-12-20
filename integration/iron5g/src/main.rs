//! Host side of the borrowed PHY, with a local board substitute for testing.
use iron5g_interop::{self as link, DONE, LIMIT, SLOT, START};
use nrwave::{
    remote::{self, Line, MARK},
    stack::{nas::Sim, net},
};
use std::{
    env,
    fs::File,
    io::{self, Read, Write},
    net::IpAddr,
    os::unix::net::UnixStream,
    process::Command,
    thread,
    time::Duration,
};
use sw_nr::{milenage::derive_opc, ran_core::RanCore};

struct Wire<T>(T);
impl<T: Read + Write> Line for Wire<T> {
    type Error = io::Error;
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<()> {
        self.0.read_exact(bytes)
    }
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.0.write_all(bytes)
    }
}

fn require(ok: bool, why: &str) -> Result<(), String> {
    if ok {
        Ok(())
    } else {
        Err(why.into())
    }
}

fn serve<T: Read + Write>(mut wire: Wire<T>) -> Result<u32, String> {
    // Synthetic lab subscription. Never read keys from a real SIM.
    let key = [0x46; 16];
    let sim = Sim::new("001010000000001", key, derive_opc(&key, &[0xcd; 16])).unwrap();
    let peer = [192, 0, 2, 9];
    let (sub, id) = link::provision(&sim).unwrap();
    let mut cell = RanCore::new(sub, &id, 0).map_err(|e| e.0)?;
    let io = |e: io::Error| e.to_string();
    wire.write(&[START]).map_err(io)?;
    let mut header = [0; 2];
    wire.read(&mut header).map_err(io)?;
    require(header == [MARK, b'S'], "expected SIM request")?;
    wire.write(&remote::card(&sim, peer)).map_err(io)?;
    wire.write(&(cell.ul_tb_bytes() as u16).to_le_bytes()).map_err(io)?;
    let mut echoed = false;
    for slot in 1..=LIMIT {
        wire.read(&mut header).map_err(io)?;
        if header == [MARK, DONE] {
            require(echoed, "unexpected completion")?;
            return Ok(slot - 1);
        }
        require(header == [MARK, SLOT], "expected slot request")?;
        cell.tick(slot);
        while let Some(item) = link::get(&mut wire).map_err(|e| format!("{e:?}"))? {
            cell.on_ul_item(&item).map_err(|e| e.0)?;
        }
        if let Some(packet) = cell.poll_n6() {
            let Some(IpAddr::V4(ip)) = cell.ue_address() else { return Err("no IPv4 session".into()) };
            require(!echoed && packet == net::ping(ip.octets(), peer, 1), "unexpected N6 packet")?;
            // Swap endpoints (same IPv4 checksum), then recompute the ICMP checksum.
            let mut reply = net::ping(peer, ip.octets(), 1);
            reply[20] = 0;
            reply[22..24].fill(0);
            let sum = reply[20..].as_chunks::<2>().0.iter().map(|p| u16::from_be_bytes(*p) as u32).sum::<u32>();
            let sum = (sum & 0xffff) + (sum >> 16);
            reply[22..24].copy_from_slice(&(!((sum + (sum >> 16)) as u16)).to_be_bytes());
            cell.deliver_downlink(&reply).map_err(|e| e.0)?;
            echoed = true;
        }
        while let Some(item) = cell.poll_dl_item().map_err(|e| e.0)? {
            link::put(&mut wire, &item).map_err(|e| format!("{e:?}"))?;
        }
        wire.write(&[0, 0]).map_err(io)?;
    }
    Err("slot limit reached".into())
}

fn local() -> Result<u32, String> {
    let (a, b) = UnixStream::pair().map_err(|e| e.to_string())?;
    for side in [&a, &b] {
        side.set_read_timeout(Some(Duration::from_secs(15))).map_err(|e| e.to_string())?;
    }
    let board = thread::spawn(move || {
        let mut wire = Wire(a);
        let mut cmd = [0];
        wire.read(&mut cmd).map_err(|e| e.to_string())?;
        require(cmd == [START], "bad start")?;
        link::run(&mut wire).map_err(|e| format!("UE: {e:?}"))
    });
    let network = serve(Wire(b));
    let ue = board.join().map_err(|_| "UE panicked")?;
    match (network, ue) {
        (Ok(slots), Ok(())) => Ok(slots),
        (a, b) => Err(format!("network {a:?}, board {b:?}")),
    }
}

fn main() -> Result<(), String> {
    let slots = match env::args().skip(1).collect::<Vec<_>>().as_slice() {
        [] => local()?,
        [mode, port] if mode == "board" => {
            let device = File::options().read(true).write(true).open(port).map_err(|e| e.to_string())?;
            let flag = if cfg!(target_os = "macos") { "-f" } else { "-F" };
            let status = Command::new("stty")
                .args([flag, port, "raw", "-echo", "min", "0", "time", "100"])
                .status()
                .map_err(|e| e.to_string())?;
            require(status.success(), "could not configure serial port")?;
            serve(Wire(device))?
        }
        _ => return Err("usage: iron5g-interop [board PORT]".into()),
    };
    println!("PASS Iron5G UE: registration, IPv4 session and N6 ping/pong in {slots} slots");
    // The QEMU harness stops the VM after reading the verdict. Linux panics if init exits.
    #[cfg(target_os = "linux")]
    if std::process::id() == 1 {
        loop {
            thread::park();
        }
    }
    Ok(())
}

#[test]
fn borrowed_phy_round_trip() {
    local().unwrap();
}
