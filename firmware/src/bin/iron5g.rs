//! Iron5G borrowed PHY. The USB host supplies the simulated cell and test SIM.
//! This image does not power up the RF front end.
#![no_std]
#![no_main]

#[path = "../radio.rs"]
#[allow(dead_code)]
mod radio;
#[path = "../usb.rs"]
#[allow(dead_code)]
mod usb;

use esp_hal::clock::CpuClock;
use nrwave::remote::Line;
use usb::Usb;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_hal::main]
fn main() -> ! {
    let _chip = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    esp_alloc::heap_allocator!(size: 192 * 1024);
    loop {
        if Usb.poll() == Some(iron5g_interop::START) && iron5g_interop::run(&mut Usb).is_err() {
            let _ = Usb.write(b"ERR\r\n");
        }
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    let _ = Usb.write(b"PANIC\r\n");
    loop {
        core::hint::spin_loop();
    }
}
