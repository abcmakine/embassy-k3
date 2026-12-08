//! Pad configuration (pin muxing).
//!
//! MAIN pads: `PADCONFIGn` at 0x000F_4000 + offset; MCU pads at 0x0408_4000 +
//! offset. The offsets are the ones used by `J722S_IOPAD()` /
//! `J722S_MCU_IOPAD()` in Linux device trees. The registers sit in partition 1
//! of their CTRL_MMR, which must be unlocked with the kick sequence first.
//!
//! Linux configures pads from its device tree at boot; only touch pads that
//! Linux does not use.

use core::ptr::{read_volatile, write_volatile};

const MAIN_PADCFG: usize = 0x000F_0000;
const MCU_PADCFG: usize = 0x0408_0000;
const PADCONFIG0: usize = 0x4000;
const LOCK1_KICK0: usize = 0x5008;
const LOCK1_KICK1: usize = 0x500C;
pub(crate) const KICK0_UNLOCK: u32 = 0x68EF_3490;
pub(crate) const KICK1_UNLOCK: u32 = 0xD172_BC5A;

/// Pull resistors disabled (`PIN_OUTPUT` / `PULL_DISABLE` in TI DT macros).
pub const PULL_DISABLE: u32 = 1 << 16;
/// Pull-up selected (with pulls enabled).
pub const PULL_UP: u32 = 1 << 17;
/// Input buffer enabled (`INPUT_EN`).
pub const INPUT_EN: u32 = 1 << 18;

/// Push-pull output, no pull. `INPUT_EN` can be added to read the pad back through GPIO.
pub const PIN_OUTPUT: u32 = PULL_DISABLE;
/// Input, no pull.
pub const PIN_INPUT: u32 = INPUT_EN | PULL_DISABLE;
/// Input with pull-up.
pub const PIN_INPUT_PULLUP: u32 = INPUT_EN | PULL_UP;

/// Unlock partition 1 of a CTRL_MMR (pad config, clock gating, ...).
pub(crate) fn unlock_partition1(ctrl_mmr_base: usize) {
    // SAFETY: documented kick sequence on CTRL_MMR lock registers.
    unsafe {
        write_volatile((ctrl_mmr_base + LOCK1_KICK0) as *mut u32, KICK0_UNLOCK);
        write_volatile((ctrl_mmr_base + LOCK1_KICK1) as *mut u32, KICK1_UNLOCK);
    }
}

fn write_pad(base: usize, offset: u32, mux: u8, config: u32) {
    unlock_partition1(base);
    let reg = (base + PADCONFIG0 + offset as usize) as *mut u32;
    // SAFETY: pad configuration register.
    unsafe { write_volatile(reg, config | (mux as u32 & 0xF)) };
}

/// Configure a MAIN domain pad: `offset` as in `J722S_IOPAD(offset, ...)`.
pub fn set_main(offset: u32, mux: u8, config: u32) {
    write_pad(MAIN_PADCFG, offset, mux, config);
}

/// Configure an MCU domain pad: `offset` as in `J722S_MCU_IOPAD(offset, ...)`.
pub fn set_mcu(offset: u32, mux: u8, config: u32) {
    write_pad(MCU_PADCFG, offset, mux, config);
}

/// Current value of a MAIN pad register.
pub fn get_main(offset: u32) -> u32 {
    // SAFETY: pad configuration register (readable while locked).
    unsafe { read_volatile((MAIN_PADCFG + PADCONFIG0 + offset as usize) as *const u32) }
}

/// Current value of an MCU pad register.
pub fn get_mcu(offset: u32) -> u32 {
    // SAFETY: pad configuration register (readable while locked).
    unsafe { read_volatile((MCU_PADCFG + PADCONFIG0 + offset as usize) as *const u32) }
}
