//! I2C master driver (TI OMAP-style I2C controller), blocking, with the
//! `embedded-hal` 1.0 [`I2c`](embedded_hal::i2c::I2c) trait.
//!
//! Adjacent operations of the same direction in a transaction are merged into
//! one controller transfer; a repeated start separates reads from writes, and
//! the last transfer ends with a stop, as `embedded-hal` specifies. 7-bit
//! addresses only. Zero-length writes (address probes) are supported.
//!
//! WKUP_I2C0 is not offered: it carries the PMIC.
//!
//! Pin muxing is left to the device tree / [`crate::pinmux`]. Linux must not
//! drive the same controller (device tree `status = "reserved"`).
//!
//! Register offsets: TI MCU+ SDK `source/drivers/i2c/v0/cslr_i2c.h`.

use core::marker::PhantomData;
use core::ptr::{read_volatile, write_volatile};

use embassy_hal_internal::{Peri, PeripheralType};
use embedded_hal::i2c::{self as ehi2c, ErrorKind, NoAcknowledgeSource, Operation};

use crate::mode::{Blocking, Mode};
use crate::{gtc, tisci};

const SYSC: usize = 0x10;
const SYSS: usize = 0x90;
const IE: usize = 0x84;
const STAT: usize = 0x88;
const BUF: usize = 0x94;
const CNT: usize = 0x98;
const DATA: usize = 0x9C;
const CON: usize = 0xA4;
const OA: usize = 0xA8;
const SA: usize = 0xAC;
const PSC: usize = 0xB0;
const SCLL: usize = 0xB4;
const SCLH: usize = 0xB8;

const SYSC_SRST: u32 = 1 << 1;
const SYSS_RDONE: u32 = 1 << 0;

const STAT_AL: u32 = 1 << 0;
const STAT_NACK: u32 = 1 << 1;
const STAT_ARDY: u32 = 1 << 2;
const STAT_RRDY: u32 = 1 << 3;
const STAT_XRDY: u32 = 1 << 4;
const STAT_BB: u32 = 1 << 12;
const STAT_ALL: u32 = 0x7FFF;

const CON_STT: u32 = 1 << 0;
const CON_STP: u32 = 1 << 1;
const CON_TRX: u32 = 1 << 9;
const CON_MST: u32 = 1 << 10;
const CON_EN: u32 = 1 << 15;

/// Clear both FIFOs; thresholds of one byte.
const BUF_CLEAR: u32 = (1 << 14) | (1 << 6);

/// Functional clock id (`PISYS_CLK`) of every I2C in TISCI.
const TISCI_FCLK: u32 = 2;

/// I2C errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// TISCI could not power the controller.
    Power(tisci::Error),
    /// The device did not acknowledge its address or a data byte.
    Nack(NoAcknowledgeSource),
    /// Another master took the bus.
    ArbitrationLoss,
    /// The bus stayed busy or a transfer did not finish in time.
    Timeout,
    /// The bus frequency is 0 or above 400 kHz.
    InvalidFrequency,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Power(e) => write!(f, "I2C power-on failed: {e:?}"),
            Error::Nack(s) => write!(f, "I2C no acknowledge ({s:?})"),
            Error::ArbitrationLoss => f.write_str("I2C arbitration lost"),
            Error::Timeout => f.write_str("I2C timeout"),
            Error::InvalidFrequency => f.write_str("I2C frequency out of range"),
        }
    }
}

impl core::error::Error for Error {}

impl ehi2c::Error for Error {
    fn kind(&self) -> ErrorKind {
        match self {
            Error::Nack(s) => ErrorKind::NoAcknowledge(*s),
            Error::ArbitrationLoss => ErrorKind::ArbitrationLoss,
            Error::Timeout => ErrorKind::Bus,
            _ => ErrorKind::Other,
        }
    }
}

/// [`I2c`] configuration.
#[non_exhaustive]
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Bus clock in Hz, up to 400 kHz.
    pub frequency: u32,
}

impl Default for Config {
    fn default() -> Self {
        Self { frequency: 400_000 }
    }
}

pub(crate) struct Info {
    base: usize,
    tisci_dev: u32,
}

pub(crate) trait SealedInstance {
    fn info() -> &'static Info;
}

/// An I2C controller.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {}

macro_rules! impl_instance {
    ($($name:ident => ($base:literal, $dev:expr),)*) => {
        $(
            impl SealedInstance for crate::peripherals::$name {
                fn info() -> &'static Info {
                    static INFO: Info = Info { base: $base, tisci_dev: $dev };
                    &INFO
                }
            }
            impl Instance for crate::peripherals::$name {}
        )*
    };
}

impl_instance! {
    I2C0 => (0x2000_0000, tisci::dev::I2C[0]),
    I2C1 => (0x2001_0000, tisci::dev::I2C[1]),
    I2C2 => (0x2002_0000, tisci::dev::I2C[2]),
    I2C3 => (0x2003_0000, tisci::dev::I2C[3]),
    I2C4 => (0x0FE8_0000, tisci::dev::I2C[4]),
    MCU_I2C0 => (0x0490_0000, tisci::dev::MCU_I2C0),
}

/// I2C controller in master mode.
pub struct I2c<'d, M: Mode> {
    info: &'static Info,
    /// Timeout per byte on the bus (9 clocks plus margin), in GTC ticks.
    byte_ticks: u64,
    _p: PhantomData<(&'d mut (), M)>,
}

impl<'d> I2c<'d, Blocking> {
    /// Power the controller, reset it and set the bus clock.
    pub fn new_blocking<T: Instance>(_peri: Peri<'d, T>, config: Config) -> Result<Self, Error> {
        if config.frequency == 0 || config.frequency > 400_000 {
            return Err(Error::InvalidFrequency);
        }
        let info = T::info();
        tisci::power_on(info.tisci_dev).map_err(Error::Power)?;
        let fclk = tisci::get_clock_freq(info.tisci_dev, TISCI_FCLK)
            .ok()
            .filter(|&f| f != 0)
            .unwrap_or(96_000_000) as u32;
        let i2c = Self {
            info,
            byte_ticks: 9 * crate::chip::GTC_HZ / config.frequency as u64 * 4,
            _p: PhantomData,
        };
        i2c.init(fclk, config.frequency)?;
        Ok(i2c)
    }
}

impl<'d, M: Mode> I2c<'d, M> {
    #[inline(always)]
    fn r(&self, off: usize) -> u32 {
        // SAFETY: I2C MMIO of a powered controller.
        unsafe { read_volatile((self.info.base + off) as *const u32) }
    }

    #[inline(always)]
    fn w(&self, off: usize, v: u32) {
        // SAFETY: as above.
        unsafe { write_volatile((self.info.base + off) as *mut u32, v) }
    }

    fn init(&self, fclk: u32, freq: u32) -> Result<(), Error> {
        self.w(CON, 0);
        self.w(SYSC, SYSC_SRST);
        self.w(CON, CON_EN); // the reset completes only while enabled
        let deadline = gtc::now() + crate::chip::GTC_HZ / 100; // 10 ms
        while self.r(SYSS) & SYSS_RDONE == 0 {
            if gtc::now() > deadline {
                return Err(Error::Timeout);
            }
        }
        self.w(CON, 0);
        self.w(SYSC, 0); // no auto-idle

        // Internal clock: about 4 MHz for standard mode, 12 MHz for fast mode.
        let internal = if freq > 100_000 { 12_000_000 } else { 4_000_000 };
        let psc = (0..256u32)
            .find(|p| fclk / (p + 1) <= internal + 1_000_000)
            .unwrap_or(255);
        let iclk = fclk / (psc + 1);
        let div = iclk.div_ceil(freq);
        let high = div / 2;
        let low = div - high;
        self.w(PSC, psc);
        self.w(SCLL, low.saturating_sub(7));
        self.w(SCLH, high.saturating_sub(5));

        self.w(OA, 0);
        self.w(IE, 0);
        self.w(BUF, BUF_CLEAR);
        self.w(STAT, STAT_ALL);
        self.w(CON, CON_EN);
        Ok(())
    }

    fn wait_bus_free(&self) -> Result<(), Error> {
        let deadline = gtc::now() + self.byte_ticks * 4;
        while self.r(STAT) & STAT_BB != 0 {
            if gtc::now() > deadline {
                return Err(Error::Timeout);
            }
        }
        Ok(())
    }

    /// Stop the bus after an error and drain the controller.
    fn abort(&self) {
        self.w(CON, self.r(CON) | CON_STP);
        let deadline = gtc::now() + self.byte_ticks * 4;
        while self.r(STAT) & STAT_BB != 0 && gtc::now() < deadline {}
        self.w(BUF, BUF_CLEAR);
        self.w(STAT, STAT_ALL);
        self.w(CON, CON_EN);
    }

    /// One controller transfer of `ops` (all of the same direction), merged.
    fn transfer_group(&self, addr: u8, ops: &mut [Operation<'_>], last: bool) -> Result<(), Error> {
        let write = matches!(ops.first(), Some(Operation::Write(_)));
        let len: usize = ops
            .iter()
            .map(|op| match op {
                Operation::Write(b) => b.len(),
                Operation::Read(b) => b.len(),
            })
            .sum();
        if len > 0xFFFF {
            return Err(Error::Timeout);
        }
        self.w(SA, addr as u32);
        self.w(CNT, len as u32);
        self.w(BUF, BUF_CLEAR);
        self.w(STAT, STAT_ALL);
        let mut con = CON_EN | CON_MST | CON_STT;
        if write {
            con |= CON_TRX;
        }
        if last {
            con |= CON_STP;
        }
        self.w(CON, con);

        // Byte positions within the group: (operation, offset).
        let (mut oi, mut off) = (0usize, 0usize);
        let mut done = 0usize;
        let deadline = gtc::now() + self.byte_ticks * (len as u64 + 2);
        loop {
            let st = self.r(STAT);
            if st & STAT_AL != 0 {
                self.abort();
                return Err(Error::ArbitrationLoss);
            }
            if st & STAT_NACK != 0 {
                self.abort();
                // The controller takes the first byte of a write before the
                // address phase, so a NACK right after it may be for the
                // address or for that byte.
                let src = match (write, done) {
                    (_, 0) => NoAcknowledgeSource::Address,
                    (true, 1) => NoAcknowledgeSource::Unknown,
                    _ => NoAcknowledgeSource::Data,
                };
                return Err(Error::Nack(src));
            }
            if st & STAT_XRDY != 0 {
                // Next byte to send, skipping empty operations.
                while let Some(Operation::Write(b)) = ops.get(oi) {
                    if off < b.len() {
                        self.w(DATA, b[off] as u32);
                        off += 1;
                        done += 1;
                        break;
                    }
                    oi += 1;
                    off = 0;
                }
                self.w(STAT, STAT_XRDY);
            }
            if st & STAT_RRDY != 0 {
                let v = self.r(DATA) as u8;
                while let Some(Operation::Read(b)) = ops.get_mut(oi) {
                    if off < b.len() {
                        b[off] = v;
                        off += 1;
                        done += 1;
                        break;
                    }
                    oi += 1;
                    off = 0;
                }
                self.w(STAT, STAT_RRDY);
            }
            if st & STAT_ARDY != 0 {
                self.w(STAT, STAT_ARDY);
                return if done == len { Ok(()) } else { Err(Error::Timeout) };
            }
            if gtc::now() > deadline {
                self.abort();
                return Err(Error::Timeout);
            }
        }
    }

    /// Run `operations` on the device at 7-bit address `addr` (see the
    /// module docs for how they map to the bus).
    pub fn blocking_transaction(&mut self, addr: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        if operations.is_empty() {
            return Ok(());
        }
        self.wait_bus_free()?;
        let mut start = 0;
        while start < operations.len() {
            let write = matches!(operations[start], Operation::Write(_));
            let mut end = start + 1;
            while end < operations.len() && matches!(operations[end], Operation::Write(_)) == write {
                end += 1;
            }
            let last = end == operations.len();
            self.transfer_group(addr, &mut operations[start..end], last)?;
            start = end;
        }
        Ok(())
    }

    /// Write `bytes` to the device.
    pub fn blocking_write(&mut self, addr: u8, bytes: &[u8]) -> Result<(), Error> {
        self.blocking_transaction(addr, &mut [Operation::Write(bytes)])
    }

    /// Read `buf.len()` bytes from the device.
    pub fn blocking_read(&mut self, addr: u8, buf: &mut [u8]) -> Result<(), Error> {
        self.blocking_transaction(addr, &mut [Operation::Read(buf)])
    }

    /// Write `bytes`, then read `buf.len()` bytes after a repeated start.
    pub fn blocking_write_read(&mut self, addr: u8, bytes: &[u8], buf: &mut [u8]) -> Result<(), Error> {
        self.blocking_transaction(addr, &mut [Operation::Write(bytes), Operation::Read(buf)])
    }
}

impl<M: Mode> Drop for I2c<'_, M> {
    fn drop(&mut self) {
        self.w(CON, 0);
    }
}

impl<M: Mode> ehi2c::ErrorType for I2c<'_, M> {
    type Error = Error;
}

impl<M: Mode> ehi2c::I2c for I2c<'_, M> {
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        self.blocking_transaction(address, operations)
    }
}
