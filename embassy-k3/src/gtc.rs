//! Global Timebase Counter (GTC).
//!
//! A 64-bit free-running counter in the WKUP domain shared by every core of the
//! SoC. Linux uses it for the A53 generic timers, so it is always enabled.

use core::ptr::read_volatile;

use crate::chip::GTC_CFG1_BASE;

const CNTCR: usize = 0x00;
const CNTCV_LO: usize = 0x08;
const CNTCV_HI: usize = 0x0C;
const CNTFID0: usize = 0x20;

#[inline(always)]
fn reg(offset: usize) -> *const u32 {
    (GTC_CFG1_BASE + offset) as *const u32
}

/// Current counter value.
#[inline]
pub fn now() -> u64 {
    // Read high/low/high until the high word is stable (no carry in between).
    loop {
        // SAFETY: GTC CFG1 is a readable, always-on MMIO region.
        unsafe {
            let hi = read_volatile(reg(CNTCV_HI));
            let lo = read_volatile(reg(CNTCV_LO));
            if read_volatile(reg(CNTCV_HI)) == hi {
                return ((hi as u64) << 32) | lo as u64;
            }
        }
    }
}

/// Current time in microseconds since the counter started (monotonic, never
/// wraps in practice: 2^64 µs ≈ 585 000 years).
#[inline]
pub fn now_us() -> u64 {
    now() / (crate::chip::GTC_HZ / 1_000_000)
}

/// Whether the counter is running (CNTCR.EN).
pub fn is_enabled() -> bool {
    // SAFETY: see `now`.
    unsafe { read_volatile(reg(CNTCR)) & 1 != 0 }
}

/// Frequency programmed by the boot firmware in CNTFID0, in Hz.
pub fn frequency() -> u32 {
    // SAFETY: see `now`.
    unsafe { read_volatile(reg(CNTFID0)) }
}
