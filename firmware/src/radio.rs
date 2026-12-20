//! The radio of the ESP32-S3 as a receiver of plain samples.
//!
//! The Wi-Fi hardware has an engine, meant for testing, that writes what comes
//! out of the converters straight to memory. Espressif does not document it;
//! where its registers are is known from the esp-sdr project. The analogue part
//! is brought up by Espressif's library, through `esp-phy`.
//!
//! The transmitter is off after every tuning, and only on between
//! [`turn_to_transmit`] and [`turn_to_receive`].

use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU32, Ordering};

use esp_hal::time::{Duration, Instant};
use esp_phy::PhyInitGuard;

/// Most samples in one recording.
pub const LONGEST: usize = 16_383;

/// Where recordings go. The engine can only write to certain pieces of 64 KB;
/// this is the second one, as a bit in [`MEMORY_USE`]. To the linker it is
/// part of the first stack, which is not used any more.
const BANK: usize = 0x3fcc_0000;
const BANK_BIT: u32 = 1 << 1;

pub const CONTROL: usize = 0x6003_3d5c;
pub const RUN: u32 = 1 << 31;
pub const TRIGGER: u32 = 1 << 19;
pub const DONE: u32 = 1 << 18;
pub const RATE_16M: u32 = 1 << 16;
pub const SOURCE: usize = 0x6003_3d90;
/// Both parts of the received signal.
pub const RECEIVED: u32 = 0x000c_2040;
/// Which pieces of memory belong to the engine.
pub const MEMORY_USE: usize = 0x600c_101c;
/// Gain control: 1 << 23 holds the index in the high byte.
const GAIN: usize = 0x6001_c02c;

unsafe extern "C" {
    /// The end of the variables, and of the stack.
    static _stack_end: u32;
    fn set_chanfreq(mhz: u32, bandwidth: u32);
    fn set_rf_freq_offset(crystal: u32, mhz: u32, khz: i32);
    fn stop_tx_tone(on: u32);
    fn phy_wifi_enable_set(on: u32);
    /// State of the library. The byte at 153 keeps it from choosing the power.
    static mut phy_param: [u8; 1];
    /// The functions of the library, patched or from ROM, by number.
    static g_phyFuns: *const [usize; 133];
    fn ram_wifi_tx_dig_gain_reg(gains: *const u8);
}

/// Functions in the chip's ROM.
mod rom {
    type Plain = unsafe extern "C" fn();
    type Switch = unsafe extern "C" fn(u32);

    pub fn work_mode() {
        // SAFETY: the address of `rom_pbus_workmode`.
        unsafe { core::mem::transmute::<usize, Plain>(0x4000_5e2c)() }
    }
    pub fn receiver(on: bool) {
        // SAFETY: the address of `rom_pbus_xpd_rx_on`.
        unsafe { core::mem::transmute::<usize, Switch>(0x4000_5e44)(on as u32) }
    }
    pub fn transmitter_off() {
        // SAFETY: the address of `rom_pbus_xpd_tx_off`.
        unsafe { core::mem::transmute::<usize, Plain>(0x4000_5e50)() }
    }
    pub fn receive_clock(on: bool) {
        // SAFETY: the address of `rom_set_rxclk_en`.
        unsafe { core::mem::transmute::<usize, Switch>(0x4000_5f10)(on as u32) }
    }
}

/// Reads a register.
#[inline(always)]
pub(crate) fn peek(at: usize) -> u32 {
    // SAFETY: only called with registers of the chip.
    unsafe { read_volatile(at as *const u32) }
}

/// Writes a register.
#[inline(always)]
pub(crate) fn poke(at: usize, value: u32) {
    // SAFETY: as above.
    unsafe { write_volatile(at as *mut u32, value) }
}

/// Switches the radio's part of the chip on and resets it, as ESP-IDF does
/// before it calls the library. `esp-phy` leaves that to its caller.
fn power_on() {
    const POWER: usize = 0x6000_8090;
    const FORCE_OFF: u32 = 1 << 17;
    const ISOLATION: usize = 0x6000_8094;
    const FORCE_ISOLATION: u32 = 1 << 28;
    const CLOCKS: usize = 0x6002_6014;
    /// Those of the radio, and bit 6 for the part with the engine.
    const RADIO_CLOCKS: u32 = 0x0078_078f | 1 << 6;
    const RESETS: usize = 0x6002_6018;
    /// Everything but the parts that have nothing to do with the radio.
    const RADIO_RESETS: u32 = 0b10_1010_0001_1111;
    poke(POWER, peek(POWER) & !FORCE_OFF);
    esp_hal::delay::Delay::new().delay_micros(10);
    poke(CLOCKS, peek(CLOCKS) | RADIO_CLOCKS);
    poke(RESETS, peek(RESETS) | RADIO_RESETS);
    poke(RESETS, peek(RESETS) & !RADIO_RESETS);
    poke(ISOLATION, peek(ISOLATION) & !FORCE_ISOLATION);
}

/// The system timer: 16 MHz, from the same crystal as the samples. Not for both
/// processors at the same time.
#[inline(always)]
pub fn clock() -> u64 {
    const ASK: usize = 0x6002_3004;
    const HIGH: usize = 0x6002_3040;
    const LOW: usize = 0x6002_3044;
    poke(ASK, 1 << 30);
    while peek(ASK) & 1 << 29 == 0 {}
    (peek(HIGH) as u64) << 32 | peek(LOW) as u64
}

/// Starts the engine at `at` and returns when it did. In RAM, because waiting
/// for code from flash would make it late by 2 us now and then.
#[esp_hal::ram]
pub fn trigger(at: u64, go: u32) -> u64 {
    let mut now = clock();
    while now < at {
        now = clock();
    }
    // It does not finish if it has to wait for its trigger.
    poke(CONTROL, go);
    poke(CONTROL, go | TRIGGER);
    poke(CONTROL, go);
    now
}

/// Power steps from weak to strong: the gain of the last stages, and what is
/// taken away before them, in quarters of a decibel.
const STEPS: [(u8, u16); 8] = [(0, 0), (16, 0), (32, 0), (48, 0), (49, 0), (81, 0), (82, 0), (115, 0)];
/// How many there are.
pub const POWER_STEPS: u32 = STEPS.len() as u32;

/// Sets the transmitter's gains for all rates of the library, as its test
/// version does. Nothing is sent.
fn set_power(step: u32) {
    /// Rates that have a gain each.
    const RATES: usize = 14;
    type SetMemory = unsafe extern "C" fn(u32, u32, *const u8, *const u16, *const u8, *const u8);
    const SET_MEMORY: usize = 0x210 / 4;
    let (gain, less) = STEPS[step.min(POWER_STEPS - 1) as usize];
    // SAFETY: the library has been set up, so the table is there. The places in
    // its state are those that its own code passes on.
    unsafe {
        let state = (&raw mut phy_param).cast::<u8>();
        state.add(153).write_volatile(1);
        let set = core::mem::transmute::<usize, SetMemory>((*g_phyFuns)[SET_MEMORY]);
        set(0, RATES as u32, [gain; RATES].as_ptr(), [less; RATES].as_ptr(), state.add(0x124), state.add(0x14c));
        ram_wifi_tx_dig_gain_reg([0u8; 16].as_ptr());
    }
}

const MODE: usize = 0x6000_6110;
/// Keeps both ways switched off.
const BOTH_OFF: u32 = 0xf00;

/// Keeps the transmitter on or off regardless of the Wi-Fi hardware.
fn hold_transmitter(on: bool) {
    const FRONT: usize = 0x6000_6000;
    const ON: u32 = 1 << 1;
    /// Where the gain in use is chosen, and the number of the first one.
    const CHOICE: u32 = 0xff << 10;
    const FIRST: u32 = 18;
    const TAKE_OVER: usize = 188 / 4;
    poke(MODE, peek(MODE) & !0x3000);
    poke(FRONT, peek(FRONT) & !ON | (on as u32) << 1);
    let front = peek(FRONT);
    poke(FRONT, front & !CHOICE | (front >> FIRST & 0xff) << 10);
    // SAFETY: the library has been set up. The function takes nothing.
    unsafe { core::mem::transmute::<usize, unsafe extern "C" fn()>((*g_phyFuns)[TAKE_OVER])() };
}

/// What [`Receiver::gain`] was last told. Others change the register.
static HELD: AtomicU32 = AtomicU32::new(0);

fn hold_gain() {
    poke(GAIN, peek(GAIN) & 0x003f_ffff | HELD.load(Ordering::Relaxed));
}

/// The power step for [`turn_to_transmit`].
static POWER: AtomicU32 = AtomicU32::new(0);

/// Chooses the power step, from now on and after every tuning: the library
/// chooses one of its own when it tunes, which is far stronger.
pub fn choose_power(step: u32) {
    POWER.store(step, Ordering::Relaxed);
    set_power(step);
    hold_gain();
}

/// Switches to the transmitter, without another tuning: 1 us.
///
/// The hardware turns the analogue parts round by itself, as between packets.
/// Switching those off and on would leave the receiver with an offset that takes
/// several milliseconds to go away.
pub fn turn_to_transmit() {
    hold_transmitter(true);
}

/// Switches the transmitter off and back to the receiver.
pub fn turn_to_receive() {
    hold_transmitter(false);
    // These come on by themselves after some bursts.
    poke(MODE, peek(MODE) & !BOTH_OFF);
    hold_gain();
}

/// For finding out what state the radio is in.
pub fn mode() -> u32 {
    peek(MODE)
}

/// Reads a register, or 0 outside of where those are.
pub fn look(at: usize) -> u32 {
    if (0x6000_0000..0x600d_0000).contains(&at) && at % 4 == 0 {
        peek(at)
    } else {
        0
    }
}

/// The receiver.
pub struct Receiver {
    _phy: PhyInitGuard<'static>,
}

/// The engine did not finish; holds its control register.
#[derive(Debug)]
pub struct Stuck(pub u32);

impl Receiver {
    /// Brings the radio up, and tells `report` before every step. The
    /// transmitter stays off.
    ///
    /// # Panics
    /// If the program's variables reach into the memory for recordings.
    pub fn new(mut report: impl FnMut(&str)) -> Self {
        assert!(&raw const _stack_end as usize <= BANK);
        report("power");
        power_on();
        report("library");
        let phy = esp_phy::enable_phy();
        report("receiver of the library");
        // SAFETY: after the library has been set up.
        unsafe { phy_wifi_enable_set(1) };
        let mut s = Self { _phy: phy };
        s.tune(2_412, 0, report);
        s
    }

    /// Tunes to `mhz` and `khz`, with the transmitter off. Tells `report`
    /// before every step.
    pub fn tune(&mut self, mhz: u32, khz: i32, mut report: impl FnMut(&str)) {
        // SAFETY: the library is set up, and this is the only thread.
        unsafe {
            // Calibrates on a channel it knows, then goes where we want.
            report("channel");
            set_chanfreq(2_412, 0);
            report("frequency");
            set_rf_freq_offset(0, mhz, khz);
            report("no tone");
            stop_tx_tone(1);
        }
        report("bus");
        rom::work_mode();
        report("transmitter off");
        rom::transmitter_off();
        report("receiver on");
        rom::receiver(true);
        rom::receive_clock(true);
        report("gain");
        set_power(POWER.load(Ordering::Relaxed));
        self.gain(None);
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(3) {}
    }

    /// Holds the gain at a step, or lets the hardware find it.
    pub fn gain(&mut self, step: Option<u8>) {
        HELD.store(step.map_or(0, |s| (s as u32) << 24 | 0b11 << 22), Ordering::Relaxed);
        hold_gain();
    }

    /// The gain control: the highest step is in bits 8 to 14.
    pub fn gain_register(&self) -> u32 {
        peek(GAIN)
    }

    /// Records `count` samples, the first at `at` on the [`clock`]. They stay
    /// in place until the next recording. Also returns when it started.
    pub fn record(&mut self, at: u64, count: usize) -> Result<(u64, &'static [u32]), Stuck> {
        assert!(count <= LONGEST);
        let before = peek(MEMORY_USE);
        poke(CONTROL, 0);
        poke(SOURCE, RECEIVED);
        poke(MEMORY_USE, before & !0xf | BANK_BIT);
        let go = RUN | RATE_16M | count as u32;
        let started = trigger(at, go);
        let start = Instant::now();
        let mut done = false;
        while !done && start.elapsed() < Duration::from_millis(20) {
            done = peek(CONTROL) & DONE != 0;
        }
        let state = peek(CONTROL);
        poke(CONTROL, 0);
        poke(MEMORY_USE, before);
        if !done {
            return Err(Stuck(state));
        }
        // SAFETY: nothing else uses the bank, and the engine has stopped.
        Ok((started, unsafe { core::slice::from_raw_parts(BANK as *const u32, count) }))
    }
}
