// SPDX-License-Identifier: Apache-2.0
//! GPIO (TI DaVinci-style GPIO module).
//!
//! Linux also drives GPIO lines of the same modules. Only the SET/CLR data
//! registers are write-1 atomic; the direction register is shared, so it is
//! changed with a read-modify-write that can race with Linux. Prefer lines
//! Linux does not use.
//!
//! Register offsets: TI MCU+ SDK `source/drivers/gpio/v0/cslr_gpio.h`.

use core::ptr::{read_volatile, write_volatile};

/// GPIO module.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Port {
    Gpio0,
    Gpio1,
    McuGpio0,
}

impl Port {
    const fn base(self) -> usize {
        match self {
            Port::Gpio0 => 0x0060_0000,
            Port::Gpio1 => 0x0060_1000,
            Port::McuGpio0 => 0x0420_1000,
        }
    }
}

const fn dir(n: usize) -> usize {
    0x10 + n * 0x28
}
const fn set_data(n: usize) -> usize {
    0x18 + n * 0x28
}
const fn clr_data(n: usize) -> usize {
    0x1C + n * 0x28
}
const fn in_data(n: usize) -> usize {
    0x20 + n * 0x28
}

/// One GPIO line, e.g. `Pin::new(Port::Gpio1, 15)` for GPIO1_15.
#[derive(Clone, Copy, Debug)]
pub struct Pin {
    base: usize,
    bank: usize,
    bit: u32,
}

impl Pin {
    pub const fn new(port: Port, line: u8) -> Self {
        Self {
            base: port.base(),
            bank: line as usize / 32,
            bit: 1 << (line % 32),
        }
    }

    /// Pad level (works whenever the pad's input buffer is enabled, whatever its mux).
    #[inline]
    pub fn is_high(&self) -> bool {
        // SAFETY: GPIO MMIO read.
        unsafe { read_volatile((self.base + in_data(self.bank)) as *const u32) & self.bit != 0 }
    }

    /// Drive the line high.
    #[inline]
    pub fn set_high(&self) {
        // SAFETY: write-1-to-set register.
        unsafe { write_volatile((self.base + set_data(self.bank)) as *mut u32, self.bit) }
    }

    /// Drive the line low.
    #[inline]
    pub fn set_low(&self) {
        // SAFETY: write-1-to-clear register.
        unsafe { write_volatile((self.base + clr_data(self.bank)) as *mut u32, self.bit) }
    }

    /// Make the line an output (1 = input in the DIR register).
    pub fn set_as_output(&self) {
        critical_section::with(|_| {
            let r = (self.base + dir(self.bank)) as *mut u32;
            // SAFETY: GPIO MMIO read-modify-write.
            unsafe { write_volatile(r, read_volatile(r) & !self.bit) }
        });
    }

    /// Make the line an input.
    pub fn set_as_input(&self) {
        critical_section::with(|_| {
            let r = (self.base + dir(self.bank)) as *mut u32;
            // SAFETY: GPIO MMIO read-modify-write.
            unsafe { write_volatile(r, read_volatile(r) | self.bit) }
        });
    }
}
