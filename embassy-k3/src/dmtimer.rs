//! DMTimer - 32-bit dual-mode timer.
//!
//! Register offsets: TI MCU+ SDK `source/kernel/nortos/dpl/common/TimerP.c`
//! and the AM67A TRM.

use core::ptr::{read_volatile, write_volatile};

use crate::chip::{DMTIMER_BASE, DMTIMER_IRQ};

const TIDR: usize = 0x00;
const IRQ_STATUS_RAW: usize = 0x24;
const IRQ_STATUS: usize = 0x28;
const IRQ_ENABLE_SET: usize = 0x2C;
const IRQ_ENABLE_CLR: usize = 0x30;
const TCLR: usize = 0x38;
const TCRR: usize = 0x3C;
const TLDR: usize = 0x40;
const TWPS: usize = 0x48;

const TCLR_ST: u32 = 1 << 0;
const TCLR_AR: u32 = 1 << 1;

const TWPS_TCLR: u32 = 1 << 0;
const TWPS_TCRR: u32 = 1 << 1;
const TWPS_TLDR: u32 = 1 << 2;

/// Overflow interrupt (bit 1 of IRQSTATUS / IRQENABLE).
pub const IRQ_OVF: u32 = 1 << 1;

/// MAIN domain DMTimer instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Instance {
    Timer0 = 0,
    Timer1,
    Timer2,
    Timer3,
    Timer4,
    Timer5,
    Timer6,
    Timer7,
}

/// Register-level access to one DMTimer.
#[derive(Clone, Copy, Debug)]
pub struct DmTimer {
    base: usize,
    irq: u16,
}

impl DmTimer {
    /// Access a timer instance. The caller is responsible for exclusive use.
    pub const fn new(instance: Instance) -> Self {
        Self {
            base: DMTIMER_BASE[instance as usize],
            irq: DMTIMER_IRQ[instance as usize],
        }
    }

    /// VIM interrupt line of this timer.
    pub const fn irq(&self) -> u16 {
        self.irq
    }

    #[inline(always)]
    fn read(&self, offset: usize) -> u32 {
        // SAFETY: MMIO of a powered DMTimer.
        unsafe { read_volatile((self.base + offset) as *const u32) }
    }

    #[inline(always)]
    fn write(&self, offset: usize, value: u32) {
        // SAFETY: MMIO of a powered DMTimer.
        unsafe { write_volatile((self.base + offset) as *mut u32, value) }
    }

    /// Write a register guarded by a TWPS "write pending" bit.
    #[inline(always)]
    fn write_posted(&self, offset: usize, pend: u32, value: u32) {
        while self.read(TWPS) & pend != 0 {}
        self.write(offset, value);
        while self.read(TWPS) & pend != 0 {}
    }

    /// IP revision register. Faults (data abort) if the timer is not powered.
    pub fn revision(&self) -> u32 {
        self.read(TIDR)
    }

    /// Stop the timer and mask/clear its interrupts.
    pub fn stop(&self) {
        self.write_posted(TCLR, TWPS_TCLR, 0);
        self.write(IRQ_ENABLE_CLR, 0x7);
        self.write(IRQ_STATUS, 0x7);
    }

    /// Fire the overflow interrupt once, `ticks` timer clocks from now.
    pub fn start_oneshot(&self, ticks: u32) {
        let ticks = ticks.max(1);
        self.write_posted(TCLR, TWPS_TCLR, 0);
        self.write(IRQ_STATUS, 0x7);
        self.write_posted(TCRR, TWPS_TCRR, 0u32.wrapping_sub(ticks));
        self.write(IRQ_ENABLE_SET, IRQ_OVF);
        self.write_posted(TCLR, TWPS_TCLR, TCLR_ST);
    }

    /// Fire the overflow interrupt every `ticks` timer clocks.
    pub fn start_periodic(&self, ticks: u32) {
        let reload = 0u32.wrapping_sub(ticks.max(1));
        self.write_posted(TCLR, TWPS_TCLR, 0);
        self.write(IRQ_STATUS, 0x7);
        self.write_posted(TLDR, TWPS_TLDR, reload);
        self.write_posted(TCRR, TWPS_TCRR, reload);
        self.write(IRQ_ENABLE_SET, IRQ_OVF);
        self.write_posted(TCLR, TWPS_TCLR, TCLR_ST | TCLR_AR);
    }

    /// Current counter value.
    pub fn counter(&self) -> u32 {
        self.read(TCRR)
    }

    /// Whether an overflow is pending (raw status, regardless of enable).
    pub fn overflow_pending(&self) -> bool {
        self.read(IRQ_STATUS_RAW) & IRQ_OVF != 0
    }

    /// Clear the overflow status; returns whether it was set.
    pub fn clear_overflow(&self) -> bool {
        let set = self.read(IRQ_STATUS_RAW) & IRQ_OVF != 0;
        self.write(IRQ_STATUS, IRQ_OVF);
        if self.read(IRQ_STATUS) & IRQ_OVF != 0 {
            self.write(IRQ_STATUS, IRQ_OVF);
        }
        set
    }
}
