//! McSPI master driver, blocking and async, with `embedded-hal` 1.0 and
//! `embedded-hal-async` device traits.
//!
//! The controller runs in single-channel master mode. Chip selects are the
//! controller's own CS lines (McSPI channels), asserted with `CHxCONF.FORCE`
//! for a whole transaction, so "write register address, then read data"
//! transactions work as expected. Several devices on one controller share it
//! through a mutex:
//!
//! - async: [`SpiDevice`] over an [`embassy_sync::mutex::Mutex`] of `Spi<Async>`
//! - blocking: [`BlockingSpiDevice`] over an
//!   [`embassy_sync::blocking_mutex::Mutex`] of `RefCell<Spi<_>>`
//!
//! Async transfers use the 64-byte FIFO (32 bytes each way) and the
//! end-of-word interrupt: one interrupt per 32-byte chunk, the CPU is free
//! while a chunk shifts out.
//!
//! Linux must not have a driver bound to the controller (device tree
//! `status = "reserved"`): the interrupt also reaches the A53, and Linux's
//! `omap2_mcspi` handler clears `IRQENABLE`, which loses the end-of-word
//! interrupt and stalls async transfers.
//!
//! Register offsets: TI MCU+ SDK `source/drivers/mcspi/v0/cslr_mcspi.h`.

use core::cell::RefCell;
use core::future::poll_fn;
use core::marker::PhantomData;
use core::ptr::{read_volatile, write_volatile};
use core::task::Poll;

use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::waitqueue::AtomicWaker;
use embedded_hal::spi::{self as ehspi, ErrorKind, Mode as SpiMode, Operation, Phase, Polarity};

use crate::{gtc, tisci, vim};

const SYSCONFIG: usize = 0x110;
const SYSSTATUS: usize = 0x114;
const IRQSTATUS: usize = 0x118;
const IRQENABLE: usize = 0x11C;
const MODULCTRL: usize = 0x128;
const XFERLEVEL: usize = 0x17C;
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
const CONF_FFEW: u32 = 1 << 27; // TX FIFO enabled
const CONF_FFER: u32 = 1 << 28; // RX FIFO enabled
const CONF_CLKG: u32 = 1 << 29; // one-clock-cycle granularity divider

const STAT_RXS: u32 = 1 << 0;
const STAT_TXS: u32 = 1 << 1;
const STAT_EOT: u32 = 1 << 2;
const STAT_TXFFF: u32 = 1 << 4;

const IRQ_EOW: u32 = 1 << 17;

/// Bytes per async chunk: the 64-byte FIFO split between TX and RX.
const FIFO_HALF: usize = 32;

/// Which data line carries MOSI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PinDir {
    /// D0 = MOSI, D1 = MISO (DT `ti,pindir-d0-out-d1-in`).
    D0OutD1In,
    /// D0 = MISO, D1 = MOSI (controller default).
    D0InD1Out,
}

/// Controller configuration.
#[non_exhaustive]
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub pin_dir: PinDir,
    /// VIM priority of the controller interrupt (async driver only; 0 = highest).
    pub irq_priority: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            pin_dir: PinDir::D0OutD1In,
            irq_priority: 8,
        }
    }
}

/// Per-chip-select configuration.
#[derive(Clone, Copy, Debug)]
pub struct DeviceConfig {
    /// Maximum SCLK frequency; the nearest lower achievable one is used.
    pub frequency: u32,
    pub mode: SpiMode,
}

/// SPI errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The controller did not answer in time.
    Timeout,
    /// Power-up through TISCI failed.
    Power(tisci::Error),
}

impl ehspi::Error for Error {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

pub(crate) struct Info {
    base: usize,
    tisci_dev: u32,
    irq: u16,
    waker: &'static AtomicWaker,
    on_irq: fn(),
}

pub(crate) trait SealedInstance {
    fn info() -> &'static Info;
}

/// A McSPI controller.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {}

macro_rules! impl_instance {
    ($($name:ident => ($base:literal, $dev:expr, $irq:literal),)*) => {
        $(
            impl SealedInstance for crate::peripherals::$name {
                fn info() -> &'static Info {
                    static WAKER: AtomicWaker = AtomicWaker::new();
                    fn on_irq() {
                        handle_irq(<crate::peripherals::$name as SealedInstance>::info());
                    }
                    static INFO: Info = Info {
                        base: $base,
                        tisci_dev: $dev,
                        irq: $irq,
                        waker: &WAKER,
                        on_irq,
                    };
                    &INFO
                }
            }
            impl Instance for crate::peripherals::$name {}
        )*
    };
}

// IRQ lines: `CSLR_R5FSS0_CORE0_INTR_{MCU_,}MCSPIn_INTR_SPI_0`.
impl_instance! {
    MCSPI0 => (0x2010_0000, tisci::dev::MCSPI[0], 204),
    MCSPI1 => (0x2011_0000, tisci::dev::MCSPI[1], 205),
    MCSPI2 => (0x2012_0000, tisci::dev::MCSPI[2], 206),
    MCU_MCSPI0 => (0x04B0_0000, tisci::dev::MCU_MCSPI[0], 207),
    MCU_MCSPI1 => (0x04B1_0000, tisci::dev::MCU_MCSPI[1], 208),
}

fn handle_irq(info: &Info) {
    // SAFETY: McSPI MMIO.
    unsafe {
        let en = read_volatile((info.base + IRQENABLE) as *const u32);
        let st = read_volatile((info.base + IRQSTATUS) as *const u32);
        if st & en & IRQ_EOW != 0 {
            // Mask it; the waiting task sees the status bit and clears it.
            write_volatile((info.base + IRQENABLE) as *mut u32, en & !IRQ_EOW);
            info.waker.wake();
        }
    }
}

mod sealed {
    pub trait SealedMode {}
}

/// Driver mode: [`Blocking`] or [`Async`].
pub trait Mode: sealed::SealedMode {}

/// Blocking driver (busy-waits on the controller).
pub struct Blocking;
/// Async driver (FIFO + interrupt); can also do blocking transfers.
pub struct Async;
impl sealed::SealedMode for Blocking {}
impl sealed::SealedMode for Async {}
impl Mode for Blocking {}
impl Mode for Async {}

/// McSPI controller in master mode.
pub struct Spi<'d, M: Mode> {
    info: &'static Info,
    fclk: u32,
    pin_dir: PinDir,
    _p: PhantomData<(&'d mut (), M)>,
}

impl<'d> Spi<'d, Blocking> {
    /// Power the controller through TISCI, reset it and configure master mode.
    pub fn new_blocking<T: Instance>(_peri: Peri<'d, T>, config: Config) -> Result<Self, Error> {
        Self::new_inner(T::info(), config)
    }
}

impl<'d> Spi<'d, Async> {
    /// Like [`Spi::new_blocking`], and enable the controller interrupt for async transfers.
    pub fn new<T: Instance>(_peri: Peri<'d, T>, config: Config) -> Result<Self, Error> {
        let spi = Self::new_inner(T::info(), config)?;
        vim::register(spi.info.irq, vim::Trigger::Level, config.irq_priority, spi.info.on_irq);
        Ok(spi)
    }

    /// Run a sequence of operations with chip select `cs` asserted throughout,
    /// waiting for the controller asynchronously.
    pub async fn transaction(
        &mut self,
        cs: u8,
        cfg: &DeviceConfig,
        ops: &mut [Operation<'_, u8>],
    ) -> Result<(), Error> {
        let ch = cs as usize & 3;
        let (conf, extclk) = self.conf(cfg);
        let conf = conf | CONF_FFER | CONF_FFEW | CONF_FORCE;
        self.write(chctrl(ch), extclk);
        self.write(chconf(ch), conf);
        let mut result = Ok(());
        for op in ops {
            result = match op {
                Operation::Read(buf) => self.async_transfer(ch, extclk, buf, &[]).await,
                Operation::Write(buf) => self.async_transfer(ch, extclk, &mut [], buf).await,
                Operation::Transfer(r, w) => self.async_transfer(ch, extclk, r, w).await,
                Operation::TransferInPlace(buf) => self.async_transfer_in_place(ch, extclk, buf).await,
                Operation::DelayNs(ns) => {
                    busy_wait_ns(*ns);
                    Ok(())
                }
            };
            if result.is_err() {
                break;
            }
        }
        self.write(chconf(ch), conf & !(CONF_FORCE | CONF_FFER | CONF_FFEW));
        self.write(chctrl(ch), extclk);
        result
    }

    async fn async_transfer(&mut self, ch: usize, extclk: u32, read: &mut [u8], write: &[u8]) -> Result<(), Error> {
        let n = read.len().max(write.len());
        let mut off = 0;
        while off < n {
            let len = (n - off).min(FIFO_HALF);
            let mut chunk = [0u8; FIFO_HALF];
            for (i, b) in chunk[..len].iter_mut().enumerate() {
                *b = write.get(off + i).copied().unwrap_or(0);
            }
            self.async_chunk(ch, extclk, &mut chunk[..len]).await?;
            for (i, b) in chunk[..len].iter().enumerate() {
                if let Some(d) = read.get_mut(off + i) {
                    *d = *b;
                }
            }
            off += len;
        }
        Ok(())
    }

    async fn async_transfer_in_place(&mut self, ch: usize, extclk: u32, buf: &mut [u8]) -> Result<(), Error> {
        for chunk in buf.chunks_mut(FIFO_HALF) {
            self.async_chunk(ch, extclk, chunk).await?;
        }
        Ok(())
    }

    /// Shift `buf.len()` (<= 32) bytes out and replace them with the bytes received.
    async fn async_chunk(&mut self, ch: usize, extclk: u32, buf: &mut [u8]) -> Result<(), Error> {
        let len = buf.len() as u32;
        // Word count for EOW; RX almost-full at `len` bytes; TX almost-empty unused.
        self.write(XFERLEVEL, (len << 16) | ((len - 1) << 8));
        self.write(IRQSTATUS, IRQ_EOW);
        self.write(chctrl(ch), extclk | 1); // EN: (re)loads the word counter
        for &b in buf.iter() {
            while self.read(chstat(ch)) & STAT_TXFFF != 0 {}
            self.write(tx(ch), b as u32);
        }

        let info = self.info;
        poll_fn(|cx| {
            info.waker.register(cx.waker());
            if self.read(IRQSTATUS) & IRQ_EOW != 0 {
                return Poll::Ready(());
            }
            critical_section::with(|_| {
                let en = self.read(IRQENABLE);
                self.write(IRQENABLE, en | IRQ_EOW);
            });
            // Re-check: the transfer may have finished before the enable.
            if self.read(IRQSTATUS) & IRQ_EOW != 0 {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        critical_section::with(|_| {
            let en = self.read(IRQENABLE);
            self.write(IRQENABLE, en & !IRQ_EOW);
        });
        self.write(IRQSTATUS, IRQ_EOW);

        let mut res = Ok(());
        for b in buf.iter_mut() {
            // RXS, not RXFFE: the newest word sits in the RX register, which
            // the FIFO-empty flag does not count (RXFFE reads 1 with one word
            // pending).
            if let Err(e) = self.wait(|s| s.read(chstat(ch)) & STAT_RXS != 0) {
                res = Err(e);
                break;
            }
            *b = self.read(rx(ch)) as u8;
        }
        self.write(chctrl(ch), extclk); // disable until the next chunk
        res
    }
}

impl<'d, M: Mode> Spi<'d, M> {
    fn new_inner(info: &'static Info, config: Config) -> Result<Self, Error> {
        tisci::power_on(info.tisci_dev).map_err(Error::Power)?;
        let fclk = tisci::get_clock_freq(info.tisci_dev, 0).unwrap_or(50_000_000) as u32;
        let spi = Self {
            info,
            fclk,
            pin_dir: config.pin_dir,
            _p: PhantomData,
        };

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
        unsafe { read_volatile((self.info.base + offset) as *const u32) }
    }

    #[inline(always)]
    fn write(&self, offset: usize, value: u32) {
        // SAFETY: MMIO of a powered McSPI.
        unsafe { write_volatile((self.info.base + offset) as *mut u32, value) }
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

    /// CHxCONF value for a device (chip select not forced, FIFOs off).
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

    fn blocking_transfer_in_place(&self, ch: usize, buf: &mut [u8]) -> Result<(), Error> {
        for b in buf {
            *b = self.xfer_byte(ch, *b)?;
        }
        Ok(())
    }

    fn blocking_transfer(&self, ch: usize, read: &mut [u8], write: &[u8]) -> Result<(), Error> {
        let n = read.len().max(write.len());
        for i in 0..n {
            let r = self.xfer_byte(ch, write.get(i).copied().unwrap_or(0))?;
            if let Some(d) = read.get_mut(i) {
                *d = r;
            }
        }
        Ok(())
    }

    /// Run a sequence of operations with chip select `cs` asserted throughout,
    /// busy-waiting on the controller.
    pub fn blocking_transaction(
        &mut self,
        cs: u8,
        cfg: &DeviceConfig,
        ops: &mut [Operation<'_, u8>],
    ) -> Result<(), Error> {
        let ch = cs as usize & 3;
        self.begin(ch, cfg);
        let mut result = Ok(());
        for op in ops {
            result = match op {
                Operation::Read(buf) => {
                    buf.fill(0);
                    self.blocking_transfer_in_place(ch, buf)
                }
                Operation::Write(buf) => self.blocking_transfer(ch, &mut [], buf),
                Operation::Transfer(r, w) => self.blocking_transfer(ch, r, w),
                Operation::TransferInPlace(buf) => self.blocking_transfer_in_place(ch, buf),
                Operation::DelayNs(ns) => {
                    busy_wait_ns(*ns);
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
}

impl<M: Mode> Drop for Spi<'_, M> {
    fn drop(&mut self) {
        vim::disable(self.info.irq);
        self.write(IRQENABLE, 0);
    }
}

fn busy_wait_ns(ns: u32) {
    let until = gtc::now() + (ns as u64).div_ceil(5);
    while gtc::now() < until {}
}

/// One chip select on a shared async [`Spi`].
pub struct SpiDevice<'a, 'd, M: RawMutex> {
    bus: &'a embassy_sync::mutex::Mutex<M, Spi<'d, Async>>,
    cs: u8,
    config: DeviceConfig,
}

impl<'a, 'd, M: RawMutex> SpiDevice<'a, 'd, M> {
    /// Device on chip select `cs` of `bus`.
    pub fn new(bus: &'a embassy_sync::mutex::Mutex<M, Spi<'d, Async>>, cs: u8, config: DeviceConfig) -> Self {
        Self { bus, cs, config }
    }

    /// Change the clock / mode used for the following transactions.
    pub fn set_config(&mut self, config: DeviceConfig) {
        self.config = config;
    }
}

impl<M: RawMutex> ehspi::ErrorType for SpiDevice<'_, '_, M> {
    type Error = Error;
}

impl<M: RawMutex> embedded_hal_async::spi::SpiDevice<u8> for SpiDevice<'_, '_, M> {
    async fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Error> {
        let mut bus = self.bus.lock().await;
        bus.transaction(self.cs, &self.config, operations).await
    }
}

/// One chip select on a shared blocking [`Spi`].
pub struct BlockingSpiDevice<'a, 'd, M: RawMutex, Mo: Mode> {
    bus: &'a embassy_sync::blocking_mutex::Mutex<M, RefCell<Spi<'d, Mo>>>,
    cs: u8,
    config: DeviceConfig,
}

impl<'a, 'd, M: RawMutex, Mo: Mode> BlockingSpiDevice<'a, 'd, M, Mo> {
    /// Device on chip select `cs` of `bus`.
    pub fn new(
        bus: &'a embassy_sync::blocking_mutex::Mutex<M, RefCell<Spi<'d, Mo>>>,
        cs: u8,
        config: DeviceConfig,
    ) -> Self {
        Self { bus, cs, config }
    }

    /// Change the clock / mode used for the following transactions.
    pub fn set_config(&mut self, config: DeviceConfig) {
        self.config = config;
    }
}

impl<M: RawMutex, Mo: Mode> ehspi::ErrorType for BlockingSpiDevice<'_, '_, M, Mo> {
    type Error = Error;
}

impl<M: RawMutex, Mo: Mode> ehspi::SpiDevice<u8> for BlockingSpiDevice<'_, '_, M, Mo> {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Error> {
        self.bus
            .lock(|bus| bus.borrow_mut().blocking_transaction(self.cs, &self.config, operations))
    }
}
