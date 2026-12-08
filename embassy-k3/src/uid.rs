//! Device identification.
//!
//! The SoC exposes no readable die ID to this core; the per-device value is the
//! factory MAC address programmed in eFuse (`CTRLMMR_WKUP_MAC_ID0/1`), which
//! [`uid`] returns. [`jtag_id`] identifies the part (family, variant,
//! silicon revision), not the device.
//!
//! There is no random number generator here: the SoC's TRNG (in SA3UL) is
//! used by the secure world (OP-TEE / TIFS) and must not be touched from this
//! core. Seed a PRNG from another source, e.g. Linux over RPMsg.

use core::ptr::read_volatile;

const WKUP_CTRL_MMR: usize = 0x4300_0000;
const JTAGID: usize = 0x14;
const MAC_ID0: usize = 0x200;
const MAC_ID1: usize = 0x204;

fn rd(off: usize) -> u32 {
    // SAFETY: WKUP CTRL_MMR, partition 0 registers are readable while locked.
    unsafe { read_volatile((WKUP_CTRL_MMR + off) as *const u32) }
}

/// Unique device ID: the factory MAC address from eFuse, most significant
/// byte first (the order Linux uses for the Ethernet address).
pub fn uid() -> [u8; 6] {
    let lo = rd(MAC_ID0);
    let hi = rd(MAC_ID1) & 0xFFFF;
    let [h1, h0, ..] = (hi << 16).to_be_bytes();
    let [l3, l2, l1, l0] = lo.to_be_bytes();
    [h1, h0, l3, l2, l1, l0]
}

/// `JTAGID`: part number, variant and silicon revision (same for every chip
/// of a kind).
pub fn jtag_id() -> u32 {
    rd(JTAGID)
}
