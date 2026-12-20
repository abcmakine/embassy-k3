// SPDX-License-Identifier: Apache-2.0
//! L1 cache maintenance (Cortex-R5: 32 KiB I-cache, 32 KiB D-cache, 32-byte lines).
//!
//! The start-up code invalidates and enables both caches after the MPU is
//! configured. Memory shared with Linux or DMA engines is mapped non-cacheable
//! by the MPU table, so maintenance is only needed for buffers you choose to
//! keep in cacheable memory.

use core::arch::asm;

const LINE: usize = 32;

fn sctlr() -> u32 {
    let v: u32;
    // SAFETY: reading SCTLR has no side effects.
    unsafe { asm!("mrc p15, 0, {0}, c1, c0, 0", out(reg) v, options(nomem, nostack, preserves_flags)) };
    v
}

/// Whether the data and instruction caches are enabled.
pub fn enabled() -> bool {
    let s = sctlr();
    s & (1 << 2) != 0 && s & (1 << 12) != 0
}

fn for_each_line(addr: usize, len: usize, mut f: impl FnMut(usize)) {
    let start = addr & !(LINE - 1);
    let end = addr + len;
    let mut a = start;
    while a < end {
        f(a);
        a += LINE;
    }
}

/// Write dirty lines covering `[addr, addr + len)` back to memory (before a DMA read / another core reads).
pub fn clean(addr: usize, len: usize) {
    for_each_line(addr, len, |a| unsafe {
        asm!("mcr p15, 0, {0}, c7, c10, 1", in(reg) a, options(nostack, preserves_flags)) // DCCMVAC
    });
    aarch32_cpu::asm::dsb();
}

/// Discard cached lines covering `[addr, addr + len)` (after a DMA write / another core wrote).
///
/// Lines only partly covered by the range are cleaned first so neighbouring data is not lost.
pub fn invalidate(addr: usize, len: usize) {
    if addr % LINE != 0 {
        clean(addr, 1);
    }
    if (addr + len) % LINE != 0 {
        clean(addr + len - 1, 1);
    }
    for_each_line(addr, len, |a| unsafe {
        asm!("mcr p15, 0, {0}, c7, c6, 1", in(reg) a, options(nostack, preserves_flags)) // DCIMVAC
    });
    aarch32_cpu::asm::dsb();
}

/// Clean and invalidate `[addr, addr + len)`.
pub fn clean_invalidate(addr: usize, len: usize) {
    for_each_line(addr, len, |a| unsafe {
        asm!("mcr p15, 0, {0}, c7, c14, 1", in(reg) a, options(nostack, preserves_flags)) // DCCIMVAC
    });
    aarch32_cpu::asm::dsb();
}
