//! newmodem on the ESP32-S3: the phone, and its radio for tests from a
//! computer. Waits for orders on the USB port. It cannot transmit.
//!
//! `L` has the phone use a radio that the computer lends it, see `phone.rs`.
//!
//! `U` brings the chip's own radio up, and is answered by a line for each step.
//! Until then nothing touches it, so a board can always be flashed again after
//! a reset. From then on the board starts over if it is not asked anything for
//! a while, in case the radio has taken the USB port down with it.
//!
//! `C` and a number (1 byte) have the phone find the cell with that radio and
//! read its SIB1 so many times.
//!
//! `R` records plain samples. It is followed by the frequency in MHz (2 bytes)
//! and kHz to add (2), the gain step (1, 255 for automatic), the number of
//! samples (2) and the time of the first (8, 0 for now). The answer is `A`, the
//! time of the first sample (8), the gain register (4; that of the engine if it
//! got stuck), the number of samples (4) and the samples (4 each). Everything
//! has its lowest byte first. Times count the 16 MHz clock.
//!
//! `P` and an address (4) ask for the register there, for finding faults; the
//! answer is the 4 bytes.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

mod own;
mod phone;
mod play;
mod radio;
mod shadow;
mod stream;
mod usb;

use core::arch::asm;
use core::fmt::Write;
use core::ptr::addr_of_mut;
use core::sync::atomic::{AtomicPtr, Ordering};

use esp_hal::clock::CpuClock;
use esp_hal::delay::Delay;
use esp_hal::psram::{Psram, PsramConfig, PsramMode, SpiRamFreq};
use esp_hal::rtc_cntl::{Rtc, Rwdt, RwdtStage};
use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::Duration;
use nrwave::radio::Sample;
use nrwave::remote::Line;
use phone::Memory;
use radio::{clock, Receiver, Stuck};
use stream::{Work, KEPT};
use usb::{Silence, Usb};

esp_bootloader_esp_idf::esp_app_desc!();

/// Between setting up a recording and its start, in ticks: 1 ms.
const LEAD: u64 = 16_000;

/// Stack of the processor that the phone runs on. It is above the
/// banks that the recordings go to, where the boot loader was.
const PHONE_STACK: usize = 0x3fce_0000;
const PHONE_STACK_SIZE: usize = 52 * 1024;
/// Memory of the one that records: the half that the data cache does not use.
/// Its stack grows down from the end.
const RECORDER: usize = 0x3fcf_0000;
const RECORDER_STACK_END: usize = 0x3fcf_8000;
const _: () = assert!(RECORDER + size_of::<Work>() + 4_096 <= RECORDER_STACK_END);

/// Samples of external memory for the ring, and for bursts that are to be sent.
const OUTSIDE: usize = KEPT + play::OUTSIDE;

/// What is in the stack where it has never been used.
const UNUSED: u32 = 0xa5a5_a5a5;

/// Bytes of the phone's stack that have never been used.
pub fn stack_left() -> usize {
    // The lowest words hold a mark of the library's.
    let words = (PHONE_STACK + 256..PHONE_STACK + PHONE_STACK_SIZE).step_by(4);
    // SAFETY: reads the stack of this very processor.
    4 * words.take_while(|&at| unsafe { (at as *const u32).read_volatile() } == UNUSED).count()
}

/// Where the recorder finds its ring.
static RING: AtomicPtr<Sample> = AtomicPtr::new(core::ptr::null_mut());

#[esp_hal::main]
fn main() -> ! {
    let chip = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let config = PsramConfig { mode: PsramMode::OctalSpi, ram_frequency: SpiRamFreq::Freq80m, ..Default::default() };
    let (outside, size) = Psram::new(chip.PSRAM, config).raw_parts();
    assert!(size >= OUTSIDE * size_of::<Sample>() && outside.addr() % 64 == 0);
    RING.store(outside.cast(), Ordering::Release);
    // The program goes behind the ring.
    let first = (OUTSIDE * size_of::<Sample>()).div_ceil(0x1_0000);
    // SAFETY: nobody else has that memory, and the other processor has not been
    // started.
    let _copied = unsafe { shadow::leave_flash(outside, first, size / 0x1_0000) };
    #[cfg(feature = "iron5g-air")]
    {
        // Reserve only whole PSRAM pages after both the sample ring and the code shadow.
        let offset = (first + _copied) * 0x1_0000;
        assert!(offset < size);
        // SAFETY: PSRAM is mapped, this tail is unused, and the second core is still stopped.
        unsafe {
            esp_alloc::HEAP.add_region(esp_alloc::HeapRegion::new(
                outside.add(offset),
                size - offset,
                esp_alloc::MemoryCapability::External.into(),
            ));
        }
    }

    // SAFETY: nobody else has this memory: the linker does not know of it, and
    // the boot loader is done.
    let stack = unsafe {
        let words = core::slice::from_raw_parts_mut(PHONE_STACK as *mut u32, PHONE_STACK_SIZE / 4);
        words.fill(UNUSED);
        &mut *(PHONE_STACK as *mut Stack<PHONE_STACK_SIZE>)
    };
    let mut watchdog = Rtc::new(chip.RTC_TIMER).rwdt;
    watchdog.set_timeout(RwdtStage::Stage0, Duration::from_secs(20));
    let guard = CpuControl::new(chip.CPU_CTRL).start_app_core(stack, move || obey(watchdog));
    // It is to go on for ever.
    core::mem::forget(guard);

    // Leaves this processor's stack, which is in the way of the recordings, for
    // one of its own.
    // SAFETY: nothing returns, so the windows of the callers can be dropped.
    // `recorder` finds its stack as after a call.
    unsafe {
        asm!(
            "rsil a2, 15",
            "rsr.windowbase a2",
            "ssl a2",
            "movi a3, 1",
            "sll a3, a3",
            "wsr.windowstart a3",
            "rsync",
            "movi a0, 0",
            "mov a1, a4",
            "callx4 a5",
            in("a4") RECORDER_STACK_END - 16,
            in("a5") recorder as extern "C" fn() -> ! as usize,
            options(noreturn),
        )
    }
}

/// Switches the vector unit of this processor on.
fn vectors_on() {
    // SAFETY: lets this processor use all its registers.
    unsafe { asm!("wsr.cpenable {0}", "rsync", in(reg) 0xff) };
}

extern "C" fn recorder() -> ! {
    vectors_on();
    // SAFETY: the stacks are elsewhere, and the recordings that `R` makes are
    // over before this is asked to start. Nobody else has the memory at
    // `RECORDER`.
    unsafe { stream::run(RING.load(Ordering::Acquire), &mut *(RECORDER as *mut Work)) }
}

/// Ticks of the clock (16 MHz) that the board waits for an order before it
/// goes on the air by itself.
const ALONE: u64 = 3 * 16_000_000;

/// Waits for orders, on the processor of the phone.
fn obey(mut watchdog: Rwdt) {
    vectors_on();
    static mut MEMORY: Memory = Memory::with_network();
    // SAFETY: only named here, and this runs once.
    let memory = unsafe { &mut *addr_of_mut!(MEMORY) };
    let ring = RING.load(Ordering::Acquire);
    let mut up = None;
    let mut tuned = None;
    // Built with a SIM card, and nobody says anything for three seconds after
    // power came: the board is on its own, and goes on the air.
    let started = radio::clock();
    let mut alone = phone::has_card();
    loop {
        // The watchdog is for orders that hang, not for waiting.
        watchdog.feed();
        if alone && radio::clock() - started > ALONE {
            watchdog.enable();
            let receiver = up.get_or_insert_with(|| Receiver::new(|_| ()));
            // SAFETY: the ring is that of `recorder`.
            unsafe { phone::walk(receiver, ring, memory, || watchdog.feed()) };
        }
        let Some(order) = Usb.poll() else { continue };
        alone = false;
        match (order, &mut up) {
            (b'L', None) => phone::borrow(memory),
            (b'U', _) => {
                watchdog.enable();
                up.get_or_insert_with(|| {
                    Receiver::new(|step| {
                        let _ = write!(Usb, "{step}\r\n");
                        // Lets the line leave before the next step.
                        Delay::new().delay_millis(100);
                    })
                });
                let _ = write!(Usb, "up\r\n");
            }
            (b'C', Some(receiver)) => {
                let mut rounds = [0];
                if Usb.read(&mut rounds).is_ok() {
                    // SAFETY: the ring is that of `recorder`.
                    unsafe { phone::camp(receiver, ring, memory, rounds[0], || watchdog.feed()) };
                }
                // Whoever comes next has to tune again.
                tuned = None;
            }
            (b'N' | b'M', Some(receiver)) => {
                phone::LONG.store(order == b'M', core::sync::atomic::Ordering::Relaxed);
                // SAFETY: the ring is that of `recorder`.
                unsafe { phone::register(receiver, ring, memory, || watchdog.feed()) };
                tuned = None;
            }
            (b'T', Some(receiver)) => {
                let mut how = [0; 2];
                if Usb.read(&mut how).is_ok() {
                    // SAFETY: the ring is that of `recorder`.
                    unsafe { phone::beacon(receiver, ring, how[0], how[1], || watchdog.feed()) };
                }
                tuned = None;
            }
            (b'R', Some(receiver)) => _ = record(receiver, &mut tuned),
            (b'P', _) => {
                let mut at = [0; 4];
                if Usb.read(&mut at).is_ok() {
                    let _ = Usb.write(&radio::look(u32::from_le_bytes(at) as usize).to_le_bytes());
                }
            }
            _ => {}
        }
    }
}

/// Answers `R`. `tuned` is the frequency from the last time.
fn record(receiver: &mut Receiver, tuned: &mut Option<(u32, i32)>) -> Result<(), Silence> {
    let mut r = [0; 15];
    Usb.read(&mut r)?;
    let mhz = u16::from_le_bytes([r[0], r[1]]) as u32;
    let khz = i16::from_le_bytes([r[2], r[3]]) as i32;
    let gain = (r[4] != 255).then_some(r[4]);
    let count = (u16::from_le_bytes([r[5], r[6]]) as usize).min(radio::LONGEST);
    let at = u64::from_le_bytes(core::array::from_fn(|i| r[7 + i]));
    if *tuned != Some((mhz, khz)) {
        receiver.tune(mhz, khz, |_| ());
        *tuned = Some((mhz, khz));
    }
    receiver.gain(gain);
    let at = at.max(clock() + LEAD);
    let (at, samples, state) = match receiver.record(at, count) {
        Ok((at, samples)) => (at, samples, receiver.gain_register()),
        Err(Stuck(state)) => (at, &[][..], state),
    };
    Usb.write(b"A")?;
    Usb.write(&at.to_le_bytes())?;
    Usb.write(&state.to_le_bytes())?;
    Usb.write(&(samples.len() as u32).to_le_bytes())?;
    samples.iter().try_for_each(|s| Usb.write(&s.to_le_bytes()))
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    // Little stack may be left, so the place goes first.
    let core: u32;
    // SAFETY: reads which processor this is.
    unsafe { asm!("rsr.prid {0}", out(reg) core) };
    let (cause, address, place, stack): (u32, u32, u32, u32);
    // SAFETY: reads what the last exception left.
    unsafe {
        asm!("rsr.exccause {0}", "rsr.excvaddr {1}", "rsr.epc1 {2}", "mov {3}, a1",
            out(reg) cause, out(reg) address, out(reg) place, out(reg) stack)
    };
    let line = info.location().map_or(0, |l| l.line());
    for (name, value) in
        [(b'c', core >> 13 & 1), (b'l', line), (b'e', cause), (b'a', address), (b'p', place), (b's', stack)]
    {
        let mut text = *b" ?=????????";
        text[1] = name;
        for (i, digit) in text[3..].iter_mut().enumerate() {
            *digit = b"0123456789abcdef"[(value >> (28 - 4 * i) & 15) as usize];
        }
        let _ = Usb.write(&text);
    }
    let _ = Usb.write(b"\r\n");
    if core >> 13 & 1 == 0 {
        loop {}
    }
    loop {
        let _ = write!(Usb, "{info}\r\n");
        Delay::new().delay_millis(1000);
    }
}
