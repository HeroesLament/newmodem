//! Runs the program from the external memory instead of the flash. They share
//! one bus, and the flash is slow: while it brings code for one processor, the
//! recordings of the other cannot get out.

use crate::radio::{peek, poke};

/// Where each piece of 64 KB that the caches show comes from. Code and data
/// have one table together.
const TABLE: usize = 0x600c_5000;
const ENTRIES: usize = 512;
const PAGE: usize = 0x1_0000;
/// In an entry: there is nothing, and it is the external memory.
const NOTHING: u32 = 1 << 14;
const EXTERNAL: u32 = 1 << 15;
/// Where the data cache shows the first piece.
const DATA: usize = 0x3c00_0000;

unsafe extern "C" {
    // In the chip's ROM.
    fn Cache_WriteBack_All() -> i32;
    #[link_name = "rom_Cache_Suspend_ICache"]
    fn Cache_Suspend_ICache() -> u32;
    fn Cache_Resume_ICache(autoload: u32);
    #[link_name = "rom_Cache_Suspend_DCache"]
    fn Cache_Suspend_DCache() -> u32;
    fn Cache_Resume_DCache(autoload: u32);
    fn Cache_Invalidate_ICache_All();
    fn Cache_Invalidate_DCache_All();
}

/// Copies everything that comes from the flash to the external memory, from its
/// page `first` on, and has it come from there. `outside` is where its page 0
/// is shown, and `pages` how many are. Returns how many it took.
///
/// # Safety
/// Nobody else may use these pages, and the other processor must not run.
pub unsafe fn leave_flash(outside: *mut u8, first: usize, pages: usize) -> usize {
    let mut count = 0;
    for entry in 0..ENTRIES {
        if peek(TABLE + 4 * entry) & (NOTHING | EXTERNAL) == 0 {
            assert!(first + count < pages);
            // SAFETY: the entry is in use, so there is something to read, and
            // the page it goes to is ours.
            unsafe {
                let from = (DATA + entry * PAGE) as *const u32;
                let to = outside.add((first + count) * PAGE).cast::<u32>();
                to.copy_from_nonoverlapping(from, PAGE / 4);
            }
            count += 1;
        }
    }
    // SAFETY: what changes is the same at both places.
    unsafe { change_over(first as u32) };
    count
}

/// The second half of [`leave_flash`], which cannot come from the flash itself.
///
/// # Safety
/// As there, and the pages have to be copied.
#[esp_hal::ram]
unsafe fn change_over(first: u32) {
    // SAFETY: this, its stack and the ROM do not need the caches.
    unsafe {
        Cache_WriteBack_All();
        let code = Cache_Suspend_ICache();
        let data = Cache_Suspend_DCache();
        let mut next = first;
        for entry in 0..ENTRIES {
            let at = TABLE + 4 * entry;
            if peek(at) & (NOTHING | EXTERNAL) == 0 {
                poke(at, next | EXTERNAL);
                next += 1;
            }
        }
        Cache_Invalidate_ICache_All();
        Cache_Invalidate_DCache_All();
        Cache_Resume_DCache(data);
        Cache_Resume_ICache(code);
    }
}
