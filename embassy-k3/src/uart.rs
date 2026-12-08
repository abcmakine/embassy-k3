//! UART driver (TI 16C750-compatible UART), 8 data bits, configurable parity and stop bits.
//!
//! - RX: interrupt-driven into a ring buffer, read asynchronously
//!   (`embedded_io_async::Read`), so GPS / RC receivers never lose bytes while
//!   tasks are busy.
//! - TX: async through the 64-byte FIFO and the THR-empty interrupt
//!   (`embedded_io_async::Write`), or blocking (`embedded_io::Write`).
//!
//! Pin muxing is left to the device tree / [`crate::pinmux`].
//!
//! Register offsets: TI MCU+ SDK `source/drivers/uart/v0/hw_uart.h`.
//!
//! There is no RX/TX signal inversion in UART mode (only for IrDA,
//! `MDR2.IRRXINVERT`): inverted protocols such as SBUS need an external
//! inverter.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU16, AtomicU32, Ordering};
use core::task::Poll;

use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;

use crate::{gtc, tisci, vim};

const RHR: usize = 0x00;
const THR: usize = 0x00;
const DLL: usize = 0x00;
const IER: usize = 0x04;
const DLH: usize = 0x04;
const FCR: usize = 0x08;
const EFR: usize = 0x08;
const LCR: usize = 0x0C;
const MCR: usize = 0x10;
const LSR: usize = 0x14;
const MDR1: usize = 0x20;
const SCR: usize = 0x40;
const SYSC: usize = 0x54;
const SYSS: usize = 0x58;

const LSR_RX_FIFO_E: u32 = 1 << 0; // data ready
const LSR_RX_OE: u32 = 1 << 1;
const LSR_RX_PE: u32 = 1 << 2;
const LSR_RX_FE: u32 = 1 << 3;
const LSR_TX_FIFO_E: u32 = 1 << 5;
const LSR_TX_SR_E: u32 = 1 << 6;

const IER_RHR: u32 = 1 << 0;
const IER_THR: u32 = 1 << 1;
const IER_LINE: u32 = 1 << 2;

/// TX FIFO depth.
const TX_FIFO: usize = 64;
const RX_BUF: usize = 512;

/// UART configuration (8N1).
#[non_exhaustive]
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub baudrate: u32,
    /// Parity bit (e.g. [`Parity::Even`] for SBUS).
    pub parity: Parity,
    /// Stop bits (e.g. [`StopBits::Two`] for SBUS).
    pub stop_bits: StopBits,
    /// Internal loopback (TX connected to RX inside the UART), for self-tests.
    pub loopback: bool,
    /// VIM priority of the UART interrupt (0 = highest).
    pub irq_priority: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            baudrate: 115_200,
            parity: Parity::None,
            stop_bits: StopBits::One,
            loopback: false,
            irq_priority: 4,
        }
    }
}

/// Parity bit (8 data bits are always used).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Parity {
    None,
    Even,
    Odd,
}

/// Number of stop bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StopBits {
    One,
    Two,
}

/// UART errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// TISCI could not power the UART.
    Power(tisci::Error),
    /// The transmitter did not drain in time.
    Timeout,
    /// No divisor reaches the requested baud rate within 3 %.
    BadBaudrate,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Power(e) => write!(f, "UART power-on failed: {e:?}"),
            Error::Timeout => f.write_str("UART timeout"),
            Error::BadBaudrate => f.write_str("baud rate not reachable within 3 %"),
        }
    }
}

impl core::error::Error for Error {}

impl embedded_io::Error for Error {
    fn kind(&self) -> embedded_io::ErrorKind {
        match self {
            Error::Timeout => embedded_io::ErrorKind::TimedOut,
            Error::BadBaudrate => embedded_io::ErrorKind::InvalidInput,
            Error::Power(_) => embedded_io::ErrorKind::Other,
        }
    }
}

struct State {
    buf: [AtomicU32; RX_BUF / 4],
    head: AtomicU16, // written by the IRQ
    tail: AtomicU16, // written by the reader
    overruns: AtomicU32,
    framing: AtomicU32,
    parity: AtomicU32,
    rx_waker: AtomicWaker,
    tx_waker: AtomicWaker,
}

impl State {
    const fn new() -> Self {
        Self {
            buf: [const { AtomicU32::new(0) }; RX_BUF / 4],
            head: AtomicU16::new(0),
            tail: AtomicU16::new(0),
            overruns: AtomicU32::new(0),
            framing: AtomicU32::new(0),
            parity: AtomicU32::new(0),
            rx_waker: AtomicWaker::new(),
            tx_waker: AtomicWaker::new(),
        }
    }

    fn reset(&self) {
        self.head.store(0, Ordering::Relaxed);
        self.tail.store(0, Ordering::Relaxed);
    }

    fn put(&self, b: u8) {
        let head = self.head.load(Ordering::Relaxed) as usize;
        let next = (head + 1) % RX_BUF;
        if next == self.tail.load(Ordering::Acquire) as usize {
            self.overruns.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let w = &self.buf[head / 4];
        let shift = 8 * (head % 4);
        let v = (w.load(Ordering::Relaxed) & !(0xFF << shift)) | ((b as u32) << shift);
        w.store(v, Ordering::Relaxed);
        self.head.store(next as u16, Ordering::Release);
    }

    fn take(&self, out: &mut [u8]) -> usize {
        let head = self.head.load(Ordering::Acquire) as usize;
        let mut tail = self.tail.load(Ordering::Relaxed) as usize;
        let mut n = 0;
        while tail != head && n < out.len() {
            out[n] = (self.buf[tail / 4].load(Ordering::Relaxed) >> (8 * (tail % 4))) as u8;
            tail = (tail + 1) % RX_BUF;
            n += 1;
        }
        self.tail.store(tail as u16, Ordering::Release);
        n
    }
}

pub(crate) struct Info {
    base: usize,
    tisci_dev: u32,
    irq: u16,
    state: &'static State,
    on_irq: fn(),
}

pub(crate) trait SealedInstance {
    fn info() -> &'static Info;
}

/// A MAIN domain UART.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {}

macro_rules! impl_instance {
    ($($name:ident => ($idx:literal, $base:literal, $irq:literal),)*) => {
        $(
            impl SealedInstance for crate::peripherals::$name {
                fn info() -> &'static Info {
                    static STATE: State = State::new();
                    fn on_irq() {
                        handle_irq(<crate::peripherals::$name as SealedInstance>::info());
                    }
                    static INFO: Info = Info {
                        base: $base,
                        tisci_dev: tisci::dev::UART[$idx],
                        irq: $irq,
                        state: &STATE,
                        on_irq,
                    };
                    &INFO
                }
            }
            impl Instance for crate::peripherals::$name {}
        )*
    };
}

// IRQ lines: `CSLR_R5FSS0_CORE0_INTR_UARTn_USART_IRQ_0`.
impl_instance! {
    UART0 => (0, 0x0280_0000, 210),
    UART1 => (1, 0x0281_0000, 211),
    UART2 => (2, 0x0282_0000, 212),
    UART3 => (3, 0x0283_0000, 213),
    UART4 => (4, 0x0284_0000, 214),
    UART5 => (5, 0x0285_0000, 215),
    UART6 => (6, 0x0286_0000, 216),
}

#[inline(always)]
fn rd(base: usize, off: usize) -> u32 {
    // SAFETY: UART MMIO.
    unsafe { read_volatile((base + off) as *const u32) }
}

#[inline(always)]
fn wr(base: usize, off: usize, v: u32) {
    // SAFETY: UART MMIO.
    unsafe { write_volatile((base + off) as *mut u32, v) }
}

fn handle_irq(info: &Info) {
    let base = info.base;
    let st = info.state;
    loop {
        let lsr = rd(base, LSR);
        if lsr & LSR_RX_OE != 0 {
            st.overruns.fetch_add(1, Ordering::Relaxed);
        }
        if lsr & LSR_RX_PE != 0 {
            st.parity.fetch_add(1, Ordering::Relaxed);
        }
        if lsr & LSR_RX_FE != 0 {
            st.framing.fetch_add(1, Ordering::Relaxed);
        }
        if lsr & LSR_RX_FIFO_E == 0 {
            break;
        }
        st.put(rd(base, RHR) as u8);
    }
    st.rx_waker.wake();

    // TX FIFO empty: mask the interrupt; the writer refills and re-enables it.
    let ier = rd(base, IER);
    if ier & IER_THR != 0 && rd(base, LSR) & LSR_TX_FIFO_E != 0 {
        wr(base, IER, ier & !IER_THR);
        st.tx_waker.wake();
    }
}

/// An initialised UART.
pub struct Uart<'d> {
    info: &'static Info,
    /// Functional clock in Hz.
    fclk: u32,
    _p: PhantomData<&'d mut ()>,
}

/// Oversampling mode (MDR1) and divisor for `baudrate`: 16x or 13x,
/// whichever is closer, within 3 %.
fn divisor(fclk: u32, baudrate: u32) -> Result<(u32, u32), Error> {
    if baudrate == 0 {
        return Err(Error::BadBaudrate);
    }
    [(0u32, 16u32), (3, 13)]
        .into_iter()
        .map(|(mode, over)| {
            let div = ((fclk + over * baudrate / 2) / (over * baudrate)).clamp(1, 0xFFFF);
            let actual = fclk / (over * div);
            let err = actual.abs_diff(baudrate) as u64 * 1000 / baudrate as u64;
            (err, mode, div)
        })
        .min()
        .filter(|(err, _, _)| *err <= 30)
        .map(|(_, m, d)| (m, d))
        .ok_or(Error::BadBaudrate)
}

impl<'d> Uart<'d> {
    /// Power, reset and configure a UART, and start interrupt-driven reception.
    pub fn new<T: Instance>(_peri: Peri<'d, T>, config: Config) -> Result<Self, Error> {
        let info = T::info();
        let base = info.base;
        tisci::power_on(info.tisci_dev).map_err(Error::Power)?;
        let fclk = tisci::get_clock_freq(info.tisci_dev, 0)
            .ok()
            .filter(|&f| f != 0)
            .unwrap_or(48_000_000) as u32;

        wr(base, SYSC, 1 << 1); // SOFTRESET
        let deadline = gtc::now() + 200 * 10_000;
        while rd(base, SYSS) & 1 == 0 {
            if gtc::now() > deadline {
                return Err(Error::Timeout);
            }
        }

        let (mode, div) = divisor(fclk, config.baudrate)?;

        wr(base, MDR1, 7); // disable while configuring
        wr(base, LCR, 0xBF); // configuration mode B
        wr(base, EFR, rd(base, EFR) | (1 << 4)); // ENHANCED_EN
        wr(base, LCR, 0x80); // configuration mode A (DLAB)
        wr(base, DLL, div & 0xFF);
        wr(base, DLH, (div >> 8) & 0x3F);
        // Operational mode: 8 data bits, parity, stop bits.
        let parity = match config.parity {
            Parity::None => 0,
            Parity::Odd => 1 << 3,
            Parity::Even => (1 << 3) | (1 << 4),
        };
        let stop = if config.stop_bits == StopBits::Two { 1 << 2 } else { 0 };
        wr(base, LCR, 0x03 | parity | stop);
        wr(base, FCR, 0x07); // FIFO enable, clear RX and TX FIFOs, RX trigger 8
        wr(base, SCR, 0);
        wr(base, MCR, if config.loopback { 1 << 4 } else { 0 });
        wr(base, IER, 0);
        wr(base, MDR1, mode);

        // Drain anything left over, then enable reception interrupts.
        while rd(base, LSR) & LSR_RX_FIFO_E != 0 {
            let _ = rd(base, RHR);
        }
        info.state.reset();
        vim::register(info.irq, vim::Trigger::Level, config.irq_priority, info.on_irq);
        wr(base, IER, IER_RHR | IER_LINE);

        Ok(Self {
            info,
            fclk,
            _p: PhantomData,
        })
    }

    /// Change the baud rate, keeping parity, stop bits and the receive
    /// buffer. Takes effect at once: bytes still in the TX FIFO go out at
    /// the new rate (call [`Uart::flush`] first to avoid that), and a byte
    /// being received at that moment is lost. For receivers that negotiate
    /// their speed (CRSF) or GNSS auto-baud.
    pub fn set_baudrate(&mut self, baudrate: u32) -> Result<(), Error> {
        let (mode, div) = divisor(self.fclk, baudrate)?;
        let base = self.info.base;
        // The divisor registers share addresses with RHR / IER: keep the
        // interrupt handler out while they are mapped.
        critical_section::with(|_| {
            let lcr = rd(base, LCR);
            wr(base, MDR1, 7); // disable while configuring
            wr(base, LCR, 0x80); // configuration mode A (DLAB)
            wr(base, DLL, div & 0xFF);
            wr(base, DLH, (div >> 8) & 0x3F);
            wr(base, LCR, lcr);
            wr(base, MDR1, mode);
        });
        Ok(())
    }

    /// Write all bytes, busy-waiting for FIFO space.
    pub fn blocking_write(&mut self, data: &[u8]) {
        for &b in data {
            while rd(self.info.base, LSR) & LSR_TX_FIFO_E == 0 {}
            wr(self.info.base, THR, b as u32);
        }
    }

    /// Busy-wait until everything has been sent.
    pub fn blocking_flush(&mut self) {
        while rd(self.info.base, LSR) & LSR_TX_SR_E == 0 {}
    }

    /// Wait until the TX FIFO is empty (interrupt-driven).
    async fn wait_tx_empty(&mut self) {
        let info = self.info;
        poll_fn(|cx| {
            info.state.tx_waker.register(cx.waker());
            if rd(info.base, LSR) & LSR_TX_FIFO_E != 0 {
                return Poll::Ready(());
            }
            critical_section::with(|_| wr(info.base, IER, rd(info.base, IER) | IER_THR));
            Poll::Pending
        })
        .await
    }

    /// Write all bytes, waiting for FIFO space asynchronously (64 bytes per interrupt).
    pub async fn write(&mut self, data: &[u8]) {
        for chunk in data.chunks(TX_FIFO) {
            self.wait_tx_empty().await;
            for &b in chunk {
                wr(self.info.base, THR, b as u32);
            }
        }
    }

    /// Wait until everything has been handed to the transmitter, then until
    /// the last byte has left the shift register.
    pub async fn flush(&mut self) {
        self.wait_tx_empty().await;
        // At most one character time once the FIFO is empty.
        while rd(self.info.base, LSR) & LSR_TX_SR_E == 0 {}
    }

    /// Read whatever has been received, without waiting.
    pub fn try_read(&mut self, buf: &mut [u8]) -> usize {
        self.info.state.take(buf)
    }

    /// Wait until at least one byte is available, then read as much as fits.
    pub async fn read(&mut self, buf: &mut [u8]) -> usize {
        if buf.is_empty() {
            return 0;
        }
        let st = self.info.state;
        poll_fn(|cx| {
            st.rx_waker.register(cx.waker());
            match st.take(buf) {
                0 => Poll::Pending,
                n => Poll::Ready(n),
            }
        })
        .await
    }

    /// Bytes dropped because the ring buffer or the hardware FIFO was full.
    pub fn overruns(&self) -> u32 {
        self.info.state.overruns.load(Ordering::Relaxed)
    }

    /// Framing errors seen (wrong baud rate, noise).
    pub fn framing_errors(&self) -> u32 {
        self.info.state.framing.load(Ordering::Relaxed)
    }

    /// Bytes received with a wrong parity bit (counted, still delivered).
    pub fn parity_errors(&self) -> u32 {
        self.info.state.parity.load(Ordering::Relaxed)
    }
}

impl Drop for Uart<'_> {
    fn drop(&mut self) {
        vim::disable(self.info.irq);
        wr(self.info.base, IER, 0);
        self.info.state.reset();
    }
}

impl embedded_io::ErrorType for Uart<'_> {
    type Error = Error;
}

impl embedded_io::Write for Uart<'_> {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Error> {
        self.blocking_write(buf);
        Ok(buf.len())
    }
    fn flush(&mut self) -> Result<(), Error> {
        self.blocking_flush();
        Ok(())
    }
}

impl embedded_io_async::Read for Uart<'_> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Error> {
        Ok(Uart::read(self, buf).await)
    }
}

impl embedded_io_async::Write for Uart<'_> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Error> {
        Uart::write(self, buf).await;
        Ok(buf.len())
    }
    async fn flush(&mut self) -> Result<(), Error> {
        Uart::flush(self).await;
        Ok(())
    }
}
