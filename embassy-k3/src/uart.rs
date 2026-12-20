// SPDX-License-Identifier: Apache-2.0
//! UART driver (TI 16C750-compatible UART).
//!
//! - TX: blocking, through the 64-byte FIFO (`embedded_io::Write`).
//! - RX: interrupt-driven into a ring buffer, read asynchronously
//!   (`embedded_io_async::Read`), so GPS / RC receivers never lose bytes while
//!   tasks are busy.
//!
//! Register offsets: TI MCU+ SDK `source/drivers/uart/v0/hw_uart.h`.

use core::future::poll_fn;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering};
use core::task::Poll;

use embassy_sync::waitqueue::AtomicWaker;

use crate::chip::{UART_BASE, UART_IRQ};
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
const LSR_RX_FE: u32 = 1 << 3;
const LSR_TX_FIFO_E: u32 = 1 << 5;
const LSR_TX_SR_E: u32 = 1 << 6;

const IER_RHR: u32 = 1 << 0;
const IER_LINE: u32 = 1 << 2;

const RX_BUF: usize = 512;

/// A MAIN domain UART.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Instance {
    Uart0 = 0,
    Uart1,
    Uart2,
    Uart3,
    Uart4,
    Uart5,
    Uart6,
}

/// UART configuration (8N1).
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub baudrate: u32,
    /// Internal loopback (TX connected to RX inside the UART), for self-tests.
    pub loopback: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self { baudrate: 115_200, loopback: false }
    }
}

/// UART errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Power(tisci::Error),
    Timeout,
    /// No divisor reaches the requested baud rate within 3 %.
    BadBaudrate,
}

impl embedded_io::Error for Error {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::Other
    }
}

struct State {
    buf: [AtomicU32; RX_BUF / 4],
    head: AtomicU16, // written by the IRQ
    tail: AtomicU16, // written by the reader
    overruns: AtomicU32,
    framing: AtomicU32,
    waker: AtomicWaker,
    taken: AtomicBool,
}

impl State {
    const fn new() -> Self {
        Self {
            buf: [const { AtomicU32::new(0) }; RX_BUF / 4],
            head: AtomicU16::new(0),
            tail: AtomicU16::new(0),
            overruns: AtomicU32::new(0),
            framing: AtomicU32::new(0),
            waker: AtomicWaker::new(),
            taken: AtomicBool::new(false),
        }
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

static STATE: [State; 7] = [const { State::new() }; 7];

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

fn on_irq(idx: usize) {
    let base = UART_BASE[idx];
    let st = &STATE[idx];
    loop {
        let lsr = rd(base, LSR);
        if lsr & LSR_RX_OE != 0 {
            st.overruns.fetch_add(1, Ordering::Relaxed);
        }
        if lsr & LSR_RX_FE != 0 {
            st.framing.fetch_add(1, Ordering::Relaxed);
        }
        if lsr & LSR_RX_FIFO_E == 0 {
            break;
        }
        st.put(rd(base, RHR) as u8);
    }
    st.waker.wake();
}

macro_rules! irq_fns {
    ($($i:literal),*) => { [$( { fn h() { on_irq($i) } h as fn() } ),*] };
}
static IRQ_HANDLERS: [fn(); 7] = irq_fns!(0, 1, 2, 3, 4, 5, 6);

/// Allow [`Uart::new`] to be called again for `instance` (after dropping it).
pub fn release(instance: Instance) {
    let idx = instance as usize;
    vim::disable(UART_IRQ[idx]);
    wr(UART_BASE[idx], IER, 0);
    STATE[idx].head.store(0, Ordering::Relaxed);
    STATE[idx].tail.store(0, Ordering::Relaxed);
    STATE[idx].taken.store(false, Ordering::Release);
}

/// An initialised UART.
pub struct Uart {
    idx: usize,
    base: usize,
}

impl Uart {
    /// Power, reset and configure a UART, and start interrupt-driven reception.
    pub fn new(instance: Instance, config: Config) -> Result<Self, Error> {
        let idx = instance as usize;
        if STATE[idx].taken.swap(true, Ordering::AcqRel) {
            panic!("UART{} already in use", idx);
        }
        let dev = tisci::dev::UART[idx];
        tisci::power_on(dev).map_err(Error::Power)?;
        let fclk = tisci::get_clock_freq(dev, 0).ok().filter(|&f| f != 0).unwrap_or(48_000_000) as u32;
        let base = UART_BASE[idx];

        wr(base, SYSC, 1 << 1); // SOFTRESET
        let deadline = gtc::now() + 200 * 10_000;
        while rd(base, SYSS) & 1 == 0 {
            if gtc::now() > deadline {
                return Err(Error::Timeout);
            }
        }

        // Pick 16x or 13x oversampling, whichever is closer.
        let (mode, div) = [(0u32, 16u32), (3, 13)]
            .into_iter()
            .map(|(mode, over)| {
                let div = ((fclk + over * config.baudrate / 2) / (over * config.baudrate)).clamp(1, 0xFFFF);
                let actual = fclk / (over * div);
                let err = actual.abs_diff(config.baudrate) as u64 * 1000 / config.baudrate as u64;
                (err, mode, div)
            })
            .min()
            .filter(|(err, _, _)| *err <= 30)
            .map(|(_, m, d)| (m, d))
            .ok_or(Error::BadBaudrate)?;

        wr(base, MDR1, 7); // disable while configuring
        wr(base, LCR, 0xBF); // configuration mode B
        wr(base, EFR, rd(base, EFR) | (1 << 4)); // ENHANCED_EN
        wr(base, LCR, 0x80); // configuration mode A (DLAB)
        wr(base, DLL, div & 0xFF);
        wr(base, DLH, (div >> 8) & 0x3F);
        wr(base, LCR, 0x03); // operational, 8N1
        wr(base, FCR, 0x07); // FIFO enable, clear RX and TX FIFOs, RX trigger 8
        wr(base, SCR, 0);
        wr(base, MCR, if config.loopback { 1 << 4 } else { 0 });
        wr(base, IER, 0);
        wr(base, MDR1, mode);

        // Drain anything left over, then enable reception interrupts.
        while rd(base, LSR) & LSR_RX_FIFO_E != 0 {
            let _ = rd(base, RHR);
        }
        vim::register(UART_IRQ[idx], vim::Trigger::Level, 4, IRQ_HANDLERS[idx]);
        wr(base, IER, IER_RHR | IER_LINE);

        Ok(Self { idx, base })
    }

    /// Write all bytes, waiting for FIFO space.
    pub fn blocking_write(&mut self, data: &[u8]) {
        for &b in data {
            while rd(self.base, LSR) & LSR_TX_FIFO_E == 0 {}
            wr(self.base, THR, b as u32);
        }
    }

    /// Wait until everything has been sent.
    pub fn blocking_flush(&mut self) {
        while rd(self.base, LSR) & LSR_TX_SR_E == 0 {}
    }

    /// Read whatever has been received, without waiting.
    pub fn try_read(&mut self, buf: &mut [u8]) -> usize {
        STATE[self.idx].take(buf)
    }

    /// Wait until at least one byte is available, then read as much as fits.
    pub async fn read(&mut self, buf: &mut [u8]) -> usize {
        if buf.is_empty() {
            return 0;
        }
        let st = &STATE[self.idx];
        poll_fn(|cx| {
            st.waker.register(cx.waker());
            match st.take(buf) {
                0 => Poll::Pending,
                n => Poll::Ready(n),
            }
        })
        .await
    }

    /// Bytes dropped because the ring buffer or the hardware FIFO was full.
    pub fn overruns(&self) -> u32 {
        STATE[self.idx].overruns.load(Ordering::Relaxed)
    }

    /// Framing errors seen (wrong baud rate, noise).
    pub fn framing_errors(&self) -> u32 {
        STATE[self.idx].framing.load(Ordering::Relaxed)
    }
}

impl embedded_io::ErrorType for Uart {
    type Error = Error;
}

impl embedded_io::Write for Uart {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Error> {
        self.blocking_write(buf);
        Ok(buf.len())
    }
    fn flush(&mut self) -> Result<(), Error> {
        self.blocking_flush();
        Ok(())
    }
}

impl embedded_io_async::Read for Uart {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Error> {
        Ok(Uart::read(self, buf).await)
    }
}

impl embedded_io_async::Write for Uart {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Error> {
        self.blocking_write(buf);
        Ok(buf.len())
    }
}
