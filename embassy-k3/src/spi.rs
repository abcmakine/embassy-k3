// SPDX-License-Identifier: Apache-2.0
//! McSPI master driver (blocking), with `embedded-hal` 1.0 `SpiBus` / `SpiDevice`.
//!
//! The controller runs in single-channel master mode. Each chip select is a
//! McSPI channel; [`SpiDevice`] asserts it with `CHxCONF.FORCE` for the whole
//! transaction, so multi-operation transactions (write register address, then
//! read data) work as expected.
//!
//! Register offsets: TI MCU+ SDK `source/drivers/mcspi/v0/cslr_mcspi.h`.

use core::cell::RefCell;
use core::ptr::{read_volatile, write_volatile};

use critical_section::Mutex;
use embedded_hal::spi::{self, ErrorKind, ErrorType, Mode, Operation, Phase, Polarity};

use crate::{gtc, tisci};

const SYSCONFIG: usize = 0x110;
const SYSSTATUS: usize = 0x114;
const IRQSTATUS: usize = 0x118;
const IRQENABLE: usize = 0x11C;
const MODULCTRL: usize = 0x128;
const fn chconf(ch: usize) -> usize {
    0x12C + 0x14 * ch
}
const fn chstat(ch: usize) -> usize {
    0x130 + 0x14 * ch
}
const fn chctrl(ch: usize) -> usize {
    0x134 + 0x14 * ch
}
const fn tx(ch: usize) -> usize {
    0x138 + 0x14 * ch
}
const fn rx(ch: usize) -> usize {
    0x13C + 0x14 * ch
}

const CONF_PHA: u32 = 1 << 0;
const CONF_POL: u32 = 1 << 1;
const CONF_EPOL: u32 = 1 << 6; // chip select active low
const CONF_WL_8: u32 = 7 << 7;
const CONF_DPE0: u32 = 1 << 16; // 1 = no transmission on D0
const CONF_DPE1: u32 = 1 << 17; // 1 = no transmission on D1
const CONF_IS: u32 = 1 << 18; // 1 = receive on D1
const CONF_FORCE: u32 = 1 << 20;
const CONF_CLKG: u32 = 1 << 29; // one-clock-cycle granularity divider

const STAT_RXS: u32 = 1 << 0;
const STAT_TXS: u32 = 1 << 1;
const STAT_EOT: u32 = 1 << 2;

/// Which data line carries MOSI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PinDir {
    /// D0 = MOSI, D1 = MISO (DT `ti,pindir-d0-out-d1-in`).
    D0OutD1In,
    /// D0 = MISO, D1 = MOSI (controller default).
    D0InD1Out,
}

/// A McSPI instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Instance {
    Mcspi0,
    Mcspi1,
    Mcspi2,
    McuMcspi0,
    McuMcspi1,
}

impl Instance {
    const fn base(self) -> usize {
        match self {
            Instance::Mcspi0 => 0x2010_0000,
            Instance::Mcspi1 => 0x2011_0000,
            Instance::Mcspi2 => 0x2012_0000,
            Instance::McuMcspi0 => 0x04B0_0000,
            Instance::McuMcspi1 => 0x04B1_0000,
        }
    }
    const fn tisci_dev(self) -> u32 {
        match self {
            Instance::Mcspi0 => tisci::dev::MCSPI[0],
            Instance::Mcspi1 => tisci::dev::MCSPI[1],
            Instance::Mcspi2 => tisci::dev::MCSPI[2],
            Instance::McuMcspi0 => tisci::dev::MCU_MCSPI[0],
            Instance::McuMcspi1 => tisci::dev::MCU_MCSPI[1],
        }
    }
}

/// Controller configuration.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub pin_dir: PinDir,
}

impl Default for Config {
    fn default() -> Self {
        Self { pin_dir: PinDir::D0OutD1In }
    }
}

/// Per-chip-select configuration.
#[derive(Clone, Copy, Debug)]
pub struct DeviceConfig {
    /// Maximum SCLK frequency; the nearest lower achievable one is used.
    pub frequency: u32,
    pub mode: Mode,
}

/// SPI errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The controller did not answer in time.
    Timeout,
    /// Power-up through TISCI failed.
    Power(tisci::Error),
}

impl spi::Error for Error {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

/// McSPI controller in master mode.
pub struct Spi {
    base: usize,
    fclk: u32,
    pin_dir: PinDir,
}

impl Spi {
    /// Power the controller through TISCI, reset it and configure master mode.
    pub fn new(instance: Instance, config: Config) -> Result<Self, Error> {
        tisci::power_on(instance.tisci_dev()).map_err(Error::Power)?;
        let fclk = tisci::get_clock_freq(instance.tisci_dev(), 0).unwrap_or(50_000_000) as u32;
        let spi = Self { base: instance.base(), fclk, pin_dir: config.pin_dir };

        spi.write(SYSCONFIG, 1 << 1); // SOFTRESET
        spi.wait(|s| s.read(SYSSTATUS) & 1 != 0)?;
        // After reset every CHxCONF has EPOL = 0 (chip select active high),
        // so the chip select of a channel not used yet sits at its *active*
        // level (low) and that device receives every transfer of the other
        // channels. On the Gemstone O1 this fed the ICM-20948 set-up writes
        // into the LPS22DF, which then stopped answering until a power cycle.
        // Make every chip select active low (idle high) before any transfer.
        for ch in 0..4 {
            spi.write(chconf(ch), CONF_EPOL | CONF_WL_8);
        }
        spi.write(IRQENABLE, 0);
        spi.write(IRQSTATUS, 0xFFFF_FFFF);
        // Master, single channel, chip selects used (PIN34 = 0).
        spi.write(MODULCTRL, 1 << 0);
        Ok(spi)
    }

    /// Functional clock in Hz.
    pub fn fclk(&self) -> u32 {
        self.fclk
    }

    #[inline(always)]
    fn read(&self, offset: usize) -> u32 {
        // SAFETY: MMIO of a powered McSPI.
        unsafe { read_volatile((self.base + offset) as *const u32) }
    }

    #[inline(always)]
    fn write(&self, offset: usize, value: u32) {
        // SAFETY: MMIO of a powered McSPI.
        unsafe { write_volatile((self.base + offset) as *mut u32, value) }
    }

    fn wait(&self, done: impl Fn(&Self) -> bool) -> Result<(), Error> {
        let deadline = gtc::now() + 200 * 10_000; // 10 ms
        while !done(self) {
            if gtc::now() > deadline {
                return Err(Error::Timeout);
            }
        }
        Ok(())
    }

    /// CHxCONF value for a device (chip select not forced).
    fn conf(&self, cfg: &DeviceConfig) -> (u32, u32) {
        let div = self.fclk.div_ceil(cfg.frequency.max(1)).clamp(1, 4096) - 1;
        let mut conf = CONF_EPOL | CONF_WL_8 | CONF_CLKG | ((div & 0xF) << 2);
        if cfg.mode.phase == Phase::CaptureOnSecondTransition {
            conf |= CONF_PHA;
        }
        if cfg.mode.polarity == Polarity::IdleHigh {
            conf |= CONF_POL;
        }
        conf |= match self.pin_dir {
            PinDir::D0OutD1In => CONF_IS | CONF_DPE1,
            PinDir::D0InD1Out => CONF_DPE0,
        };
        let ctrl_extclk = ((div >> 4) & 0xFF) << 8;
        (conf, ctrl_extclk)
    }

    fn begin(&self, ch: usize, cfg: &DeviceConfig) {
        let (conf, extclk) = self.conf(cfg);
        self.write(chctrl(ch), extclk);
        self.write(chconf(ch), conf);
        self.write(chctrl(ch), extclk | 1); // EN
        self.write(chconf(ch), conf | CONF_FORCE); // assert CS
    }

    fn end(&self, ch: usize) -> Result<(), Error> {
        let r = self.wait(|s| s.read(chstat(ch)) & STAT_EOT != 0);
        let conf = self.read(chconf(ch));
        self.write(chconf(ch), conf & !CONF_FORCE);
        let ctrl = self.read(chctrl(ch));
        self.write(chctrl(ch), ctrl & !1);
        r
    }

    #[inline]
    fn xfer_byte(&self, ch: usize, b: u8) -> Result<u8, Error> {
        self.wait(|s| s.read(chstat(ch)) & STAT_TXS != 0)?;
        self.write(tx(ch), b as u32);
        self.wait(|s| s.read(chstat(ch)) & STAT_RXS != 0)?;
        Ok(self.read(rx(ch)) as u8)
    }

    fn transfer_in_place(&self, ch: usize, buf: &mut [u8]) -> Result<(), Error> {
        for b in buf {
            *b = self.xfer_byte(ch, *b)?;
        }
        Ok(())
    }

    fn transfer(&self, ch: usize, read: &mut [u8], write: &[u8]) -> Result<(), Error> {
        let n = read.len().max(write.len());
        for i in 0..n {
            let r = self.xfer_byte(ch, write.get(i).copied().unwrap_or(0))?;
            if let Some(d) = read.get_mut(i) {
                *d = r;
            }
        }
        Ok(())
    }

    /// Run a sequence of operations with chip select `cs` asserted throughout.
    pub fn transaction(&self, cs: u8, cfg: &DeviceConfig, ops: &mut [Operation<'_, u8>]) -> Result<(), Error> {
        let ch = cs as usize & 3;
        self.begin(ch, cfg);
        let mut result = Ok(());
        for op in ops {
            result = match op {
                Operation::Read(buf) => {
                    buf.fill(0);
                    self.transfer_in_place(ch, buf)
                }
                Operation::Write(buf) => self.transfer(ch, &mut [], buf),
                Operation::Transfer(r, w) => self.transfer(ch, r, w),
                Operation::TransferInPlace(buf) => self.transfer_in_place(ch, buf),
                Operation::DelayNs(ns) => {
                    let until = gtc::now() + (*ns as u64).div_ceil(5);
                    while gtc::now() < until {}
                    Ok(())
                }
            };
            if result.is_err() {
                break;
            }
        }
        let end = self.end(ch);
        result.and(end)
    }

    /// A device on chip select `cs`, sharing this controller.
    pub fn device<'a>(bus: &'a SharedSpi, cs: u8, config: DeviceConfig) -> SpiDevice<'a> {
        SpiDevice { bus, cs, config }
    }
}

/// A controller shared between several [`SpiDevice`]s.
pub type SharedSpi = Mutex<RefCell<Spi>>;

/// One chip select on a shared [`Spi`].
pub struct SpiDevice<'a> {
    bus: &'a SharedSpi,
    cs: u8,
    config: DeviceConfig,
}

impl SpiDevice<'_> {
    /// Change the clock / mode used for the following transactions.
    pub fn set_config(&mut self, config: DeviceConfig) {
        self.config = config;
    }
}

impl ErrorType for SpiDevice<'_> {
    type Error = Error;
}

impl spi::SpiDevice<u8> for SpiDevice<'_> {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Error> {
        critical_section::with(|cs| self.bus.borrow_ref(cs).transaction(self.cs, &self.config, operations))
    }
}
