//! A base station for tests, in floating point and as close to the text of
//! the standard as possible.

use super::crc::crc24c;
use super::pbch::{self, Broadcast, DmrsPosition, Spacing, ORDER, PAYLOAD, SENT};
use super::polar::Code;
use super::ssb::{self, Position, Sss, SYNC_FIRST, WIDTH};
use super::{Pci, CP, FFT_SIZE, SAMPLE_RATE_HZ};
use crate::radio::Sample;
use std::f64::consts::TAU;

#[derive(Clone, Debug)]
pub struct Scene {
    pub pci: Pci,
    pub broadcast: Broadcast,
    pub position: Position,
    pub ssb_offset: i16,
    /// First sample of the block, after its cyclic prefix.
    pub start: usize,
    pub offset_hz: f64,
    pub snr_db: f64,
    /// RMS of the signal.
    pub level: f64,
    pub seed: u64,
}

struct Noise(u64);

impl Noise {
    fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn gauss(&mut self) -> (f64, f64) {
        let r = (-(1.0 - self.uniform()).ln()).sqrt();
        let a = TAU * self.uniform();
        (r * a.cos(), r * a.sin())
    }
}

fn payload(b: &Broadcast, second_half: bool) -> [u8; PAYLOAD] {
    let mib = &b.mib;
    let mut bits = Vec::new();
    let mut put = |value: u16, width: u32| bits.extend((0..width).rev().map(|i| (value >> i & 1) as u8));
    put(b.frame, 10);
    put(second_half as u16, 1);
    put((mib.ssb_subcarrier_offset >> 4) as u16, 1);
    put(0, 2);
    put(0, 1);
    put((mib.common_spacing == Spacing::Khz30) as u16, 1);
    put((mib.ssb_subcarrier_offset & 15) as u16, 4);
    put((mib.dmrs_position == DmrsPosition::Symbol3) as u16, 1);
    put(mib.sib1_config as u16, 8);
    put(!mib.barred as u16, 1);
    put(!mib.reselection_allowed as u16, 1);
    put(0, 1);
    let mut out = [0; PAYLOAD];
    for (j, bit) in bits.into_iter().enumerate() {
        out[ORDER[j] as usize] = bit;
    }
    out
}

fn grid(s: &Scene) -> [[(f64, f64); WIDTH]; 4] {
    let mut grid = [[(0.0, 0.0); WIDTH]; 4];
    let nid2 = s.pci.get() % 3;
    for (n, (p, q)) in ssb::pss(nid2).into_iter().zip(Sss::new().sequence(s.pci)).enumerate() {
        grid[0][SYNC_FIRST + n].0 = p as f64;
        grid[2][SYNC_FIRST + n].0 = q as f64;
    }
    let mut bits = payload(&s.broadcast, s.position.second_half);
    pbch::scramble(&mut bits, s.pci);
    let mut message = bits.to_vec();
    let crc = crc24c(bits);
    message.extend((0..24).rev().map(|i| (crc >> i & 1) as u8));
    let mut sent = [0; SENT];
    Code::new(56, SENT).unwrap().encode(&message, &mut sent);
    let mut c = super::gold::Gold::new(s.pci.get() as u32);
    c.skip_bits(s.position.index as usize * SENT);
    let mut data = sent.map(|b| if b ^ c.next_bit() == 0 { 1.0 } else { -1.0 }).into_iter();
    let mut pilots = ssb::pilots(s.pci, s.position);
    let a = 0.5f64.sqrt();
    for (l, k) in pbch::subcarriers() {
        grid[l][k] = if pbch::is_pilot(k, s.pci) {
            let (re, im) = pilots.next().unwrap();
            (a * re as f64, a * im as f64)
        } else {
            (a * data.next().unwrap(), a * data.next().unwrap())
        };
    }
    assert!(pilots.next().is_none() && data.next().is_none());
    grid
}

/// Records `len` samples of the block of `s`, in noise.
pub fn recording(s: &Scene, len: usize) -> Vec<Sample> {
    let mut noise = Noise(0x9e37_79b9_7f4a_7c15 ^ (s.seed << 20));
    for _ in 0..10 {
        noise.uniform();
    }
    let mut x = vec![(0.0, 0.0); len];
    for (l, symbol) in grid(s).iter().enumerate() {
        // Carrier phase differs from symbol to symbol, as on air.
        let phase = 1.0 + 2.1 * l as f64;
        let body = s.start + l * (FFT_SIZE + CP);
        for n in 0..FFT_SIZE + CP {
            let Some(out) = (body + n).checked_sub(CP).and_then(|i| x.get_mut(i)) else { continue };
            let t = n as f64 - CP as f64;
            for (k, &(re, im)) in symbol.iter().enumerate().filter(|(_, v)| **v != (0.0, 0.0)) {
                let f = k as f64 - 120.0 + s.ssb_offset as f64;
                let (sin, cos) = (TAU * f * t / FFT_SIZE as f64 + phase).sin_cos();
                out.0 += re * cos - im * sin;
                out.1 += re * sin + im * cos;
            }
        }
    }
    // 240 subcarriers of power 1.
    let gain = s.level / (WIDTH as f64).sqrt();
    // Noise per subcarrier is that far below a subcarrier of the signal.
    let hiss = s.level * (FFT_SIZE as f64 / WIDTH as f64).sqrt() * 10f64.powf(-s.snr_db / 20.0);
    x.iter()
        .enumerate()
        .map(|(i, &(re, im))| {
            let (sin, cos) = (TAU * s.offset_hz * i as f64 / SAMPLE_RATE_HZ as f64).sin_cos();
            let (a, b) = noise.gauss();
            let turned = (re * cos - im * sin, re * sin + im * cos);
            Sample::new((turned.0 * gain + a * hiss).round() as i16, (turned.1 * gain + b * hiss).round() as i16)
        })
        .collect()
}
