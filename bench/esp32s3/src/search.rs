use core::fmt::Write;
use core::hint::black_box;

use nrwave::phy::fft::{self, Symbol};
use nrwave::phy::kernel::{assembly, compiled, Lanes};
use nrwave::phy::polar::Code;
use nrwave::phy::search::Search;
use nrwave::radio::{Sample, MAX_BURST};

use super::{parse, report, timed, Usb};

/// 2.5 ms of a live OCUDU cell, made with `newmodem record`.
static RECORDING: [Sample; MAX_BURST] = parse(include_bytes!("../cell.iq"));

pub fn run(mhz: u32) {
    let mut search = Search::new(-10);
    let (found, cycles) = timed(|| search.in_recording(black_box(&RECORDING)));
    let _ = writeln!(Usb, "{found:?}\r");
    report("cell search, 2.5 ms recording", cycles, mhz);

    let x = Symbol(*RECORDING[7_868..].first_chunk().unwrap());
    let (_, cycles) = timed(|| fft::forward_portable(black_box(&mut x.clone()), 512));
    report("512-point FFT, plain Rust", cycles, mhz);
    let (_, cycles) = timed(|| fft::forward_both_ways(black_box(&mut x.clone()), true));
    report("512-point FFT, assembly", cycles, mhz);
    let (_, cycles) = timed(|| fft::forward_both_ways(black_box(&mut x.clone()), false));
    report("512-point FFT, compiled", cycles, mhz);
    let (a, b) = ([Lanes([3; 8]); 32], [Lanes([-5; 8]); 32]);
    let mut c = a;
    let (_, cycles) = timed(|| assembly::weaker(black_box(&a), black_box(&b), black_box(&mut c)));
    report("256 polar steps, assembly", cycles, mhz);
    let (_, cycles) = timed(|| compiled::weaker(black_box(&a), black_box(&b), black_box(&mut c)));
    report("256 polar steps, compiled", cycles, mhz);

    let code = Code::new(56, 864).unwrap();
    let soft: [i8; 864] = core::array::from_fn(|i| if i * 7 % 13 < 6 { 30 } else { -30 });
    let mut bits = [0; 56];
    let (_, cycles) = timed(|| code.decode(black_box(&soft), black_box(&mut bits)));
    report("polar decode, 56 bits in 864", cycles, mhz);
}
