//! Finds out where, and for how long, the sample engine can record. A test of
//! its own, as it writes over most of the memory: it runs on the second
//! processor with a stack out of the way, while the first one waits for ever.
//! Any byte on the USB port starts it.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

#[path = "../config.rs"]
#[allow(dead_code)]
mod config;
#[path = "../radio.rs"]
#[allow(dead_code)]
mod radio;
#[path = "../usb.rs"]
#[allow(dead_code)]
mod usb;

use core::fmt::Write;
use core::ptr::addr_of_mut;

use esp_hal::clock::CpuClock;
use esp_hal::system::{CpuControl, Stack};
use radio::{clock, peek, poke, Receiver};
use usb::Usb;

esp_bootloader_esp_idf::esp_app_desc!();

const FROM: usize = 0x3fca_0000;
const TO: usize = 0x3fce_8000;
const MARK: u32 = 0xdead_beef;

#[esp_hal::main]
fn main() -> ! {
    let chip = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    while Usb.poll().is_none() {}
    static mut STACK: Stack<16_384> = Stack::new();
    let mut second = CpuControl::new(chip.CPU_CTRL);
    // SAFETY: only named here, and this runs once.
    let guard = second.start_app_core(unsafe { &mut *addr_of_mut!(STACK) }, work);
    core::mem::forget(guard);
    // The stack of this processor is about to be written over.
    // SAFETY: goes round in a circle, and uses nothing.
    unsafe { core::arch::asm!("rsil a2, 15", "2: j 2b", options(noreturn)) }
}

fn work() {
    let mut receiver = Receiver::new(|_| ());
    receiver.tune(config::CENTRE_MHZ, config::CENTRE_KHZ - 8, |_| ());
    receiver.gain(Some(78));
    let _ = write!(Usb, "up\r\n");
    for (mask, count) in [
        (1, 16_383),
        (2, 16_383),
        (4, 16_383),
        (2, 16_384),
        (3, 16_384),
        (3, 32_000),
        (6, 32_000),
        (7, 46_080),
        (7, 48_000),
        (3, 65_535),
        (8, 1_000),
    ] {
        try_it(mask, count);
    }
    rates();
    run_on();
    let _ = write!(Usb, "END\r\n");
    loop {}
}

/// How long 8,000 samples take with each of the bits whose meaning is not
/// known, instead of and next to the one for 16 MS/s.
fn rates() {
    let tries = (16..31).filter(|b| !(18..20).contains(b)).map(|b| 1 << b);
    for bits in [0].into_iter().chain(tries.clone()).chain(tries.map(|b| b | radio::RATE_16M)) {
        let before = peek(radio::MEMORY_USE);
        poke(radio::CONTROL, 0);
        poke(radio::MEMORY_USE, before & !0xf | 2);
        let start = radio::trigger(clock() + 1_600, radio::RUN | bits | 8_000);
        let mut took = 0;
        while took < 160_000 && peek(radio::CONTROL) & radio::DONE == 0 {
            took = clock() - start;
        }
        poke(radio::CONTROL, 0);
        poke(radio::MEMORY_USE, before);
        let _ = write!(Usb, "bits {bits:08x}: {took} ticks\r\n");
    }
}

/// A count that the engine never reaches, as it starts again at the beginning
/// of the bank after 16,384.
const FOR_EVER: u32 = 32_000;

/// Has it run on, and sees whether the processor can use the bank meanwhile,
/// and whether the bank can be changed on the way.
fn run_on() {
    const A: usize = 0x3fcb_0000;
    const B: usize = 0x3fcc_0000;
    const SIZE: usize = 0x1_0000;
    // SAFETY of both: as in `try_it`.
    let set =
        |from: usize| (from..from + SIZE).step_by(4).for_each(|at| unsafe { (at as *mut u32).write_volatile(MARK) });
    let fresh = |from: usize| {
        let all = (from..from + SIZE).step_by(4);
        let word = |at: &usize| unsafe { (*at as *const u32).read_volatile() != MARK };
        (
            all.clone().filter(word).count(),
            all.clone().find(word).map(|at| (at - from) / 4),
            all.rev().find(word).map(|at| (at - from) / 4),
        )
    };
    let wait = |until: u64| while clock() < until {};
    let before = peek(radio::MEMORY_USE);
    set(A);
    set(B);
    poke(radio::CONTROL, 0);
    poke(radio::SOURCE, radio::RECEIVED);
    poke(radio::MEMORY_USE, before & !0xf | 1);
    let go = radio::RUN | radio::RATE_16M | FOR_EVER;
    let start = radio::trigger(clock() + 1_600, go);
    wait(start + 4_000);
    let early = fresh(A);
    let after = clock() - start;
    let _ = write!(Usb, "running for {after} ticks: the processor sees {early:?} in the bank\r\n");
    // Is it still going after many rounds?
    wait(start + 16_384 * 100 + 1_000);
    set(A);
    let marked = clock() - start;
    wait(start + 16_384 * 100 + 14_000);
    let _ = write!(Usb, "marked until {marked}, at {}: {:?}\r\n", clock() - start, fresh(A));
    // To the other bank in the middle of a round.
    set(A);
    set(B);
    let now = clock() - start;
    let turn = start + (now / 16_384 + 2) * 16_384;
    wait(turn - 16_384 + 100);
    set(A);
    set(B);
    wait(turn + 8_000);
    poke(radio::MEMORY_USE, before & !0xf | 2);
    wait(turn + 16_000);
    poke(radio::CONTROL, 0);
    poke(radio::MEMORY_USE, before);
    let _ = write!(Usb, "changed over at 8000, stopped at 16000: {:?} and {:?}\r\n", fresh(A), fresh(B));
}

/// Records `count` samples with the banks in `mask`, and tells how long it took
/// and which memory changed.
fn try_it(mask: u32, count: u32) {
    for at in (FROM..TO).step_by(4) {
        // SAFETY: nothing of ours is there, see `main`.
        unsafe { (at as *mut u32).write_volatile(MARK) };
    }
    let before = peek(radio::MEMORY_USE);
    poke(radio::CONTROL, 0);
    poke(radio::SOURCE, radio::RECEIVED);
    poke(radio::MEMORY_USE, before & !0xf | mask);
    let go = radio::RUN | radio::RATE_16M | count;
    let start = radio::trigger(clock() + 1_600, go);
    let mut took = 0;
    while took < 160_000 && peek(radio::CONTROL) & radio::DONE == 0 {
        took = clock() - start;
    }
    let state = peek(radio::CONTROL);
    poke(radio::CONTROL, 0);
    poke(radio::MEMORY_USE, before);
    let _ =
        write!(Usb, "banks {mask:04b}, {count} samples: {took} ticks, state {state:08x}, was {before:08x}, changed");
    let changed = |at: usize| {
        // SAFETY: as above.
        unsafe { (at as *const u32).read_volatile() != MARK }
    };
    let mut at = FROM;
    while at < TO {
        if !changed(at) {
            at += 4;
            continue;
        }
        let from = at;
        while at < TO && changed(at) {
            at += 4;
        }
        let _ = write!(Usb, " {from:08x}..{at:08x}");
    }
    let _ = write!(Usb, "\r\n");
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    loop {
        let _ = write!(Usb, "{info}\r\n");
        esp_hal::delay::Delay::new().delay_millis(1000);
    }
}
