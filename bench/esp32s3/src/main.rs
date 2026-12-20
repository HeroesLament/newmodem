//! Times the library on an ESP32-S3.
//!
//! Runs from memory only. The boot loader takes the program over USB
//! (`run.sh`). Results are printed over the USB port, again and again.
#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

use core::arch::{asm, global_asm};
use core::fmt::{self, Write};
use core::hint::black_box;
use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};

use nrwave::phy::fft::{self, Symbol};
use nrwave::phy::kernel::{assembly, compiled, portable, Bytes, Check, Lanes};
use nrwave::phy::resample::{self, Bias, Phase};
use nrwave::phy::upsample;
use nrwave::phy::FFT_SIZE;
use nrwave::radio::Sample;

#[cfg(feature = "pairs")]
mod pairs;
#[cfg(feature = "search")]
mod search;
#[cfg(feature = "test")]
mod sib1;
#[cfg(feature = "test")]
mod uplink;

#[cfg(not(any(feature = "test", feature = "search", feature = "pairs")))]
compile_error!("choose what to time: --features test, search or pairs (run.sh does this)");

#[cfg(feature = "pairs")]
use pairs::run;
#[cfg(feature = "search")]
use search::run;

/// Times what newmodem does, down and up.
#[cfg(feature = "test")]
fn run(mhz: u32) {
    sib1::run(mhz);
    uplink::run(mhz);
}

/// Samples from the bytes that `newmodem` writes.
#[cfg(any(feature = "test", feature = "search"))]
const fn parse<const N: usize, const BYTES: usize>(bytes: &[u8; BYTES]) -> [Sample; N] {
    assert!(BYTES == 4 * N);
    let mut out = [Sample::ZERO; N];
    let mut i = 0;
    while i < N {
        out[i] = Sample::new(
            i16::from_le_bytes([bytes[4 * i], bytes[4 * i + 1]]),
            i16::from_le_bytes([bytes[4 * i + 2], bytes[4 * i + 3]]),
        );
        i += 1;
    }
    out
}

// The boot loader calls this like a function. Its exception handlers stay in
// place, which is all the register windows need. Nothing returns, so drop its
// windows and its small stack.
global_asm!(
    ".section .start, \"ax\"",
    ".global _start",
    ".align 4",
    "_start:",
    "entry a1, 32",
    "rsil a2, 15",
    "rsr.windowbase a2",
    "ssl a2",
    "movi a3, 1",
    "sll a3, a3",
    "wsr.windowstart a3",
    "rsync",
    "movi a0, 0",
    "movi a1, _stack_top",
    "call4 main",
    "1: j 1b",
);

#[no_mangle]
extern "C" fn main() -> ! {
    extern "C" {
        static mut _bss_start: u8;
        static mut _bss_end: u8;
    }
    // SAFETY: the linker script reserves this range for zeroed statics, and
    // none has been used yet.
    unsafe {
        let start = addr_of_mut!(_bss_start);
        start.write_bytes(0, addr_of!(_bss_end) as usize - start as usize);
    }
    stop_watchdogs();
    full_speed();
    // SAFETY: switches the vector unit on.
    unsafe { asm!("wsr.cpenable {0}", "rsync", in(reg) 0xff) };

    let mut round = 0u32;
    loop {
        round += 1;
        let mhz = measure_mhz();
        let _ = writeln!(Usb, "\r\nnewmodem on ESP32-S3, round {round}, {mhz} MHz\r");
        run(mhz);
        {
            let mut slot = [Sample::ZERO; 1_920];
            let input = [Sample::new(1_000, -1_000); 4_020];
            let (_, cycles) = timed(|| resample::resample(black_box(&input), &mut slot));
            report("quarter of a slot from 16 to 7.68 MS/s", cycles, mhz);
            report("a hundredth of a slot from 7.68 to 40 MS/s", play(), mhz);
            let (asm, rust) = compare();
            let _ =
                writeln!(Usb, "  differs from plain Rust in 6600 tries: assembly {asm}, compiled {rust} (of 1200)\r");
        }
        let start = cycle_count();
        while cycle_count().wrapping_sub(start) < mhz * 1_000_000 {}
    }
}

/// Cycles that it takes to bring 10 us to the rate at which they are played.
#[inline(never)]
fn play() -> u32 {
    #[repr(align(16))]
    struct Words([[u32; 4]; 100]);
    let mut words = Words([[0; 4]; 100]);
    let input = [Sample::new(1_000, -1_000); upsample::needed(100)];
    timed(|| upsample::fill(black_box(&input), 0, &mut words.0)).1
}

/// Runs both kinds of vector code and the plain Rust they have to match on
/// random input of all sizes. Returns how often each differs.
fn compare() -> (u32, u32) {
    let mut seed = 1u32;
    let mut random = |bits: u32| {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        (seed >> 16) as i16 >> (16 - bits)
    };
    let mut wrong = (0, 0);
    for i in 0..300 {
        let bits = 1 + i % 16;
        let x = Symbol(core::array::from_fn(|_| Sample::new(random(bits), random(bits))));
        let (mut p, mut q, mut r) = (x, x, x);
        let halvings = (
            fft::forward_portable(&mut p, 512),
            fft::forward_both_ways(&mut q, true),
            fft::forward_both_ways(&mut r, false),
        );
        wrong.0 += ((halvings.0, p) != (halvings.1, q)) as u32;
        wrong.1 += ((halvings.0, p) != (halvings.2, r)) as u32;

        let mut some = || -> [Lanes; 4] { core::array::from_fn(|_| Lanes(core::array::from_fn(|_| random(bits)))) };
        let (a, b, c) = (some(), some(), some());
        let signs = c.map(|l| Lanes(l.0.map(|v| v >> 15 | 1)));
        let n = i as usize % 5;
        let (mut p, mut q, mut r) = (c, c, c);
        portable::weaker(&a, &b, &mut p[..n]);
        assembly::weaker(&a, &b, &mut q[..n]);
        compiled::weaker(&a, &b, &mut r[..n]);
        wrong = (wrong.0 + (p != q) as u32, wrong.1 + (p != r) as u32);
        portable::combine(&a, &b, &signs, &mut p[..n]);
        assembly::combine(&a, &b, &signs, &mut q[..n]);
        compiled::combine(&a, &b, &signs, &mut r[..n]);
        wrong = (wrong.0 + (p != q) as u32, wrong.1 + (p != r) as u32);
        portable::join(&mut p[..n], &signs);
        assembly::join(&mut q[..n], &signs);
        compiled::join(&mut r[..n], &signs);
        wrong = (wrong.0 + (p != q) as u32, wrong.1 + (p != r) as u32);

        let x: [i16; 48] = core::array::from_fn(|_| random(1 + i % 16));
        let reference: [Lanes; 4] = core::array::from_fn(|_| Lanes(core::array::from_fn(|_| random(1 + i % 16))));
        let from = i as usize % 8;
        let sums = [portable::correlate, assembly::correlate].map(|f| f(&x[from..], &reference[..n], i % 12));
        wrong.0 += (sums[0] != sums[1]) as u32;

        let phases: [Phase; 12] = core::array::from_fn(|_| {
            core::array::from_fn(|_| core::array::from_fn(|_| Lanes(core::array::from_fn(|_| random(1 + i % 15)))))
        });
        let x: [Sample; 80] = core::array::from_fn(|_| Sample::new(random(1 + i % 16), random(1 + i % 16)));
        let (from, long) = (i as usize % 8, i as usize % 28);
        let mut out = [[Sample::ZERO; 28]; 2];
        let bias = Bias([random(16) as i64 * 1_000, random(16) as i64 * 1_000]);
        portable::resample(&x[from..], &mut out[0][..long], &phases, &bias);
        assembly::resample(&x[from..], &mut out[1][..long], &phases, &bias);
        wrong.0 += (out[0] != out[1]) as u32;

        let loud: [Lanes; 5] = core::array::from_fn(|_| Lanes(core::array::from_fn(|_| random(1 + i % 16))));
        let (mut p, mut q, n) = (loud, loud, i as usize % 6);
        let gain = random(16);
        portable::amplify(&mut p[..n], gain);
        assembly::amplify(&mut q[..n], gain);
        wrong.0 += (p != q || portable::loudest(&loud[..n]) != assembly::loudest(&loud[..n])) as u32;
        let wide: [Lanes; 6] = core::array::from_fn(|_| Lanes(core::array::from_fn(|_| random(16))));
        let (mut p, mut q, n) = (wide, wide, 2 * (i as usize % 4));
        let scale = random(16).max(0);
        let limit = random(7).unsigned_abs() as i16 & 127;
        portable::narrow(&mut p[..n], scale, limit);
        assembly::narrow(&mut q[..n], scale, limit);
        wrong.0 += (p != q) as u32;
        let (mut p, mut q) = (wide, wide);
        portable::widen(&mut p[..n]);
        assembly::widen(&mut q[..n]);
        wrong.0 += (p != q) as u32;

        let mut phases: [upsample::Phase; 5] = core::array::from_fn(|_| upsample::Phase {
            taps: core::array::from_fn(|_| Lanes(core::array::from_fn(|_| random(1 + i % 15)))),
            step: [0; 4],
        });
        let mut start = 0;
        for phase in &mut phases {
            let step = (random(2) & 1) as i32;
            phase.step = [4 * (step - 6), start, 0, 0];
            start += step;
        }
        #[repr(align(16))]
        struct Groups([[u32; 4]; 5]);
        let mut out = [Groups([[0; 4]; 5]), Groups([[0; 4]; 5])];
        let n = i as usize % 6;
        portable::upsample(&x[from..], &phases[..n], &mut out[0].0[..n]);
        assembly::upsample(&x[from..], &phases[..n], &mut out[1].0[..n]);
        wrong.0 += (out[0].0 != out[1].0) as u32;
        let n = i as usize % 5;

        #[repr(align(16))]
        struct Words([[u32; 4]; 4]);
        let words =
            Words(core::array::from_fn(|_| core::array::from_fn(|_| (random(16) as u32) << 16 ^ random(16) as u32)));
        let mut out = [[Lanes([0; 8]); 4]; 2];
        portable::unpack(&words.0[..n], &mut out[0][..n]);
        assembly::unpack(&words.0[..n], &mut out[1][..n]);
        wrong.0 += (out[0] != out[1]) as u32;

        let x: [Sample; FFT_SIZE + 12] = core::array::from_fn(|_| Sample::new(random(1 + i % 16), random(1 + i % 16)));
        let from = i as usize % 8;
        let phase = random(10) as i32;
        let (mut p, mut q) = (Symbol::ZERO, Symbol::ZERO);
        let halvings = (
            fft::channel_portable(&x[from..], nrwave::phy::Waveform::NARROW, phase, &mut p),
            fft::channel(&x[from..], nrwave::phy::Waveform::NARROW, phase, &mut { Symbol::ZERO }, &mut q),
        );
        wrong.0 += (halvings.0 != halvings.1 || p != q) as u32;

        let signs: [u8; 4] = core::array::from_fn(|_| random(8) as u8);
        let (mut p, mut q) = ([Lanes([0; 8]); 4], [Lanes([0; 8]); 4]);
        portable::signed(&signs, 8192, &mut p[..n]);
        assembly::signed(&signs, 8192, &mut q[..n]);
        wrong.0 += (p != q) as u32;
        let ring: [u32; 9] = core::array::from_fn(|_| (random(16) as u32) << 16 ^ random(16) as u32);
        let mut sums = [[0x1234_5678u32; 8]; 2];
        portable::add_shifted(&mut sums[0][..n + 1], &ring, i % 32);
        assembly::add_shifted(&mut sums[1][..n + 1], &ring, i % 32);
        wrong.0 += (sums[0] != sums[1]) as u32;

        // One bit less, as the products have to fit.
        let mut some = || Symbol(core::array::from_fn(|_| Sample::new(random(1 + i % 15), random(1 + i % 15))));
        let (a, b) = (some(), some());
        let (one, bits) = (a.0[0], [15 + i % 3, 15 + i % 2]);
        let (mut p, mut q) = (b, b);
        portable::turn(&a, &b, &one, bits, &mut p);
        assembly::turn(&a, &b, &one, bits, &mut q);
        portable::swap(&mut p);
        assembly::swap(&mut q);
        wrong.0 += (p != q) as u32;
        let mut sums = [c; 2];
        portable::add_turned(&a, &one, &mut sums[0][..n]);
        assembly::add_turned(&a, &one, &mut sums[1][..n]);
        wrong.0 += (sums[0] != sums[1]) as u32;

        let mut some =
            || -> [Lanes; 8] { core::array::from_fn(|_| Lanes(core::array::from_fn(|_| random(1 + i % 16)))) };
        let (y, h) = (some(), some());
        let mut out = [[Bytes::ZERO; 4]; 2];
        portable::demap(&y, &h, i % 20, &mut out[0][..n]);
        assembly::demap(&y, &h, i % 20, &mut out[1][..n]);
        wrong.0 += (out[0] != out[1]) as u32;
        let signs: [u8; 8] = core::array::from_fn(|_| random(8) as u8);
        let mut y = [y; 2];
        portable::unsign(&mut y[0][..n], &signs);
        assembly::unsign(&mut y[1][..n], &signs);
        wrong.0 += (y[0] != y[1]) as u32;
        let bits = 1 + i % 8;
        let mut some =
            || -> [Bytes; 4] { core::array::from_fn(|_| Bytes(core::array::from_fn(|_| random(bits) as i8))) };
        let (soft, message, old) = (some(), some(), some());
        let check = Check { first: Bytes(some()[0].0.map(|v| v & 63)), second: Bytes([90; 16]), sign: some()[0] };
        let (mut rest, mut checks) = ([old; 2], [[check; 4]; 2]);
        portable::gather(&soft, &message, &mut rest[0][..n], &mut checks[0]);
        assembly::gather(&soft, &message, &mut rest[1][..n], &mut checks[1]);
        wrong.0 += (rest[0] != rest[1] || checks[0] != checks[1]) as u32;
        let (mut messages, mut softs) = ([old; 2], [old; 2]);
        portable::scatter(&rest[0], &checks[0], &mut messages[0][..n], &mut softs[0]);
        assembly::scatter(&rest[0], &checks[0], &mut messages[1][..n], &mut softs[1]);
        wrong.0 += (messages[0] != messages[1] || softs[0] != softs[1]) as u32;

        let signs: [[u8; 2]; 4] = core::array::from_fn(|_| random(16).to_le_bytes());
        let mut flipped = [soft; 2];
        portable::flip(&mut flipped[0][..n], &signs);
        assembly::flip(&mut flipped[1][..n], &signs);
        wrong.0 += (flipped[0] != flipped[1]) as u32;
        wrong.0 += (portable::power(&soft[..n]) != assembly::power(&soft[..n])) as u32;
        let weight = (i % 65) as i8;
        let mut weighed = [soft; 2];
        portable::weigh(&mut weighed[0][..n], weight);
        assembly::weigh(&mut weighed[1][..n], weight);
        wrong.0 += (weighed[0] != weighed[1]) as u32;
        let (mut first, mut second) = ([old; 2], [old; 2]);
        let pairs = n / 2;
        portable::split(&soft[..2 * pairs], &mut first[0][..pairs], &mut second[0][..pairs]);
        assembly::split(&soft[..2 * pairs], &mut first[1][..pairs], &mut second[1][..pairs]);
        wrong.0 += (first[0] != first[1] || second[0] != second[1]) as u32;

        let ring: [Bytes; 17] = core::array::from_fn(|_| Bytes(core::array::from_fn(|_| random(8) as i8)));
        let z = 16 + random(8).unsigned_abs() as usize * 2 % 225;
        let by = random(12).unsigned_abs() as usize % z;
        let mut turned = [[Bytes::ZERO; 15]; 2];
        let blocks = z.div_ceil(16);
        portable::rotate(&ring, z, by, &mut turned[0][..blocks]);
        assembly::rotate(&ring, z, by, &mut turned[1][..blocks]);
        wrong.0 += (turned[0] != turned[1]) as u32;
    }
    wrong
}

fn report(what: &str, cycles: u32, mhz: u32) {
    let us = cycles / mhz;
    let _ = writeln!(Usb, "  {what}: {cycles} cycles, {}.{:03} ms\r", us / 1000, us % 1000);
}

/// Runs `f` twice and times the second run.
fn timed<T>(mut f: impl FnMut() -> T) -> (T, u32) {
    black_box(f());
    let start = cycle_count();
    let result = f();
    let cycles = cycle_count().wrapping_sub(start);
    (result, cycles)
}

fn cycle_count() -> u32 {
    let count: u32;
    // SAFETY: reads a counter.
    unsafe { asm!("rsr.ccount {0}", out(reg) count, options(nomem, nostack)) };
    count
}

fn read(register: usize) -> u32 {
    // SAFETY: only called with addresses of device registers below.
    unsafe { read_volatile(register as *const u32) }
}

fn write(register: usize, value: u32) {
    // SAFETY: only called with addresses of device registers below.
    unsafe { write_volatile(register as *mut u32, value) }
}

/// Started from flash, the boot loader leaves three watchdogs running, which
/// would reset the chip after a moment. Started over USB they are off.
fn stop_watchdogs() {
    const KEY: u32 = 0x50d8_3aa1;
    // Of the first timer group, and of the low-power part.
    for (config, protect) in [(0x6001_f048, 0x6001_f064), (0x6000_8098, 0x6000_80b0)] {
        write(protect, KEY);
        write(config, 0);
        write(protect, 0);
    }
    // The last one cannot be stopped, only told to look after itself.
    const SUPER: usize = 0x6000_80b4;
    const SUPER_PROTECT: usize = 0x6000_80b8;
    write(SUPER_PROTECT, 0x8f1d_312a);
    write(SUPER, read(SUPER) | 1 << 31);
    write(SUPER_PROTECT, 0);
}

/// The USB port keeps the 480 MHz clock running, so it only takes selecting
/// it and dividing by 2, as Espressif's own flashing stub does.
fn full_speed() {
    const CPU_PER_CONF: usize = 0x600c_0010;
    const SYSCLK_CONF: usize = 0x600c_0060;
    write(CPU_PER_CONF, read(CPU_PER_CONF) & !0b111 | 1 << 2 | 2);
    write(SYSCLK_CONF, read(SYSCLK_CONF) & !(0b11 << 10) | 1 << 10);
}

/// Compares the processor with the 16 MHz system timer.
fn measure_mhz() -> u32 {
    const CLOCK_ENABLE: usize = 0x600c_0018;
    const CONF: usize = 0x6002_3000;
    const UNIT0_OP: usize = 0x6002_3004;
    const UNIT0_LOW: usize = 0x6002_3044;
    write(CLOCK_ENABLE, read(CLOCK_ENABLE) | 1 << 29);
    write(CONF, read(CONF) | 1 << 31 | 1 << 30);
    let ticks = || {
        write(UNIT0_OP, 1 << 30);
        while read(UNIT0_OP) & 1 << 29 == 0 {}
        read(UNIT0_LOW)
    };
    let (t, c) = (ticks(), cycle_count());
    while ticks().wrapping_sub(t) < 160_000 {}
    let (t2, c2) = (ticks(), cycle_count());
    (c2.wrapping_sub(c) + 5_000) / (t2.wrapping_sub(t) / 16)
}

/// The chip's own USB serial port.
struct Usb;

impl Usb {
    /// Sends `bytes`. Gives up if nobody takes them for `patience` cycles.
    fn send(&self, bytes: &[u8], patience: u32) -> bool {
        const FIFO: usize = 0x6003_8000;
        const CONF: usize = 0x6003_8004;
        for chunk in bytes.chunks(64) {
            let start = cycle_count();
            while read(CONF) & 0b10 == 0 {
                if cycle_count().wrapping_sub(start) > patience {
                    return false;
                }
            }
            for &b in chunk {
                write(FIFO, b as u32);
            }
            write(CONF, read(CONF) | 1);
        }
        true
    }
}

impl Write for Usb {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        // It does not matter if nobody is listening.
        self.send(s.as_bytes(), 24_000_000);
        Ok(())
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    loop {
        let _ = writeln!(Usb, "{info}\r");
        let start = cycle_count();
        while cycle_count().wrapping_sub(start) < 240_000_000 {}
    }
}
