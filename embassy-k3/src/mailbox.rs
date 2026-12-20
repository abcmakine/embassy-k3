// SPDX-License-Identifier: Apache-2.0
//! Hardware mailbox (OMAP mailbox v2 style) - 32-bit message FIFOs between cores.
//!
//! Register offsets: TI MCU+ SDK `source/drivers/ipc_notify/v0/ipc_notify_v0_mailbox.h`.

use core::ptr::{read_volatile, write_volatile};

const MESSAGE: usize = 0x040;
const FIFO_STATUS: usize = 0x080;
const MSG_STATUS: usize = 0x0C0;
const IRQ_STATUS_CLR: usize = 0x104;
const IRQ_ENABLE_SET: usize = 0x108;
const IRQ_ENABLE_CLR: usize = 0x10C;

/// One FIFO of a mailbox cluster, seen from one mailbox user (interrupt output).
#[derive(Clone, Copy, Debug)]
pub struct Fifo {
    base: usize,
    fifo: usize,
    user: usize,
}

impl Fifo {
    /// `base`: cluster base address, `fifo`: 0..15, `user`: 0..3 (selects the interrupt line).
    pub const fn new(base: usize, fifo: u8, user: u8) -> Self {
        Self {
            base,
            fifo: fifo as usize & 0xF,
            user: user as usize & 0x3,
        }
    }

    #[inline(always)]
    fn read(&self, offset: usize) -> u32 {
        // SAFETY: mailbox MMIO.
        unsafe { read_volatile((self.base + offset) as *const u32) }
    }

    #[inline(always)]
    fn write(&self, offset: usize, value: u32) {
        // SAFETY: mailbox MMIO.
        unsafe { write_volatile((self.base + offset) as *mut u32, value) }
    }

    const fn new_msg_bit(&self) -> u32 {
        1 << (self.fifo * 2)
    }

    /// Number of messages waiting in the FIFO.
    pub fn pending(&self) -> u32 {
        self.read(MSG_STATUS + 4 * self.fifo) & 0x7
    }

    /// Whether the FIFO is full.
    pub fn is_full(&self) -> bool {
        self.read(FIFO_STATUS + 4 * self.fifo) & 1 != 0
    }

    /// Pop one message, if any.
    pub fn try_read(&self) -> Option<u32> {
        if self.pending() == 0 {
            None
        } else {
            Some(self.read(MESSAGE + 4 * self.fifo))
        }
    }

    /// Push one message; returns `false` if the FIFO is full.
    pub fn try_write(&self, value: u32) -> bool {
        if self.is_full() {
            return false;
        }
        self.write(MESSAGE + 4 * self.fifo, value);
        true
    }

    /// Push one message, waiting while the FIFO is full.
    pub fn write_blocking(&self, value: u32) {
        while !self.try_write(value) {}
    }

    /// Enable the "new message" interrupt of this FIFO for this user.
    pub fn enable_new_msg_irq(&self) {
        self.write(IRQ_ENABLE_SET + 0x10 * self.user, self.new_msg_bit());
    }

    /// Disable the "new message" interrupt of this FIFO for this user.
    pub fn disable_new_msg_irq(&self) {
        self.write(IRQ_ENABLE_CLR + 0x10 * self.user, self.new_msg_bit());
    }

    /// Clear the "new message" interrupt status of this FIFO for this user.
    pub fn clear_new_msg_irq(&self) {
        self.write(IRQ_STATUS_CLR + 0x10 * self.user, self.new_msg_bit());
    }
}
