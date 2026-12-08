//! Windowed watchdog (RTI DWWD) of this core.
//!
//! The MAIN R5F's watchdog is RTI8. The driver runs it in *interrupt* mode:
//! when the watchdog is not serviced in time (or serviced outside its window),
//! a fail-safe callback runs as an FIQ. FIQs are not masked by critical
//! sections, so the callback runs even if the application hangs with IRQs
//! disabled, and can e.g. stop the motor outputs.
//!
//! The reset reaction (which on K3 goes through the ESM and may reset more
//! than this core) is deliberately not offered.
//!
//! Once enabled, the RTI watchdog cannot be stopped by software, and stopping
//! the core through remoteproc does not reset it. [`Watchdog::new`] therefore
//! adopts a watchdog left running by a previous firmware: it services it and
//! rewrites the settings, which the RTI accepts while running.
//!
//! The fail-safe callback runs once per expiry. The watchdog then stays
//! expired (no further callbacks) until the application services it again.
//!
//! Register offsets: TI MCU+ SDK `source/drivers/watchdog/v1/cslr_rti.h`.
//!
//! ```ignore
//! fn fail_safe() { /* cut motor outputs */ }
//!
//! let mut cfg = watchdog::Config::default();
//! cfg.timeout_us = 50_000;
//! let mut wdt = Watchdog::new(p.WDT, cfg, fail_safe).unwrap();
//! wdt.unleash();
//! loop { /* ... */ wdt.pet(); }
//! ```

use core::marker::PhantomData;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use embassy_hal_internal::Peri;

use crate::{tisci, vim};

const BASE: usize = 0x0E0A_0000; // RTI8
const TISCI_DEV: u32 = tisci::dev::RTI8;
const TISCI_CLK: u32 = 0; // TISCI_DEV_RTI8_RTI_CLK
const IRQ: u16 = 30; // CSLR_R5FSS0_CORE0_INTR_RTI8_INTR_WWD_0
const FIQ_PRIORITY: u8 = 1; // after the remoteproc mailbox (0)

const DWDCTRL: usize = 0x90;
const DWDPRLD: usize = 0x94;
const WDSTATUS: usize = 0x98;
const WDKEY: usize = 0x9C;
const DWDCNTR: usize = 0xA0;
const WWDRXNCTRL: usize = 0xA4;
const WWDSIZECTRL: usize = 0xA8;

const DWDCTRL_ENABLE: u32 = 0xA985_59DA;
const WDKEY_FIRST: u32 = 0xE51A;
const WDKEY_SECOND: u32 = 0xA35C;
const RXN_INTERRUPT: u32 = 0xA;
const STATUS_ALL: u32 = 0x3F;
/// DWDST, KEYST, start/end time violation, DWWD status.
const STATUS_EVENTS: u32 = 0x3E;
/// The 12-bit preload counts in units of 2^13 RTI clocks.
const PRELOAD_SHIFT: u32 = 13;
const PRELOAD_MAX: u64 = 0xFFF;
/// Upper bound for the status of a recovery service to appear (5 µs of GTC).
const RECOVERY_WAIT_GTC: u64 = 1000;

/// Errors from [`Watchdog::new`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// TISCI request failed.
    Tisci(tisci::Error),
    /// The timeout is shorter than one preload step or longer than the maximum
    /// (4096 steps of 8192 RTI clocks).
    InvalidTimeout,
}

/// Part of the period, at its end, in which [`Watchdog::pet`] is accepted.
/// Servicing earlier counts as a violation, like a timeout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Window {
    /// Anywhere in the period (plain watchdog).
    Percent100,
    Percent50,
    Percent25,
    Percent12_5,
    Percent6_25,
    Percent3_125,
}

impl Window {
    fn reg(self) -> u32 {
        match self {
            Window::Percent100 => 0x5,
            Window::Percent50 => 0x50,
            Window::Percent25 => 0x500,
            Window::Percent12_5 => 0x5000,
            Window::Percent6_25 => 0x5_0000,
            Window::Percent3_125 => 0x50_0000,
        }
    }
}

/// [`Watchdog`] configuration.
#[non_exhaustive]
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Time from one service to expiry. Rounded down to a multiple of
    /// 8192 RTI clocks; [`Watchdog::timeout_us`] returns the result.
    pub timeout_us: u32,
    /// Service window.
    pub window: Window,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            timeout_us: 100_000,
            window: Window::Percent100,
        }
    }
}

static HANDLER: AtomicUsize = AtomicUsize::new(0);
static EXPIRATIONS: AtomicU32 = AtomicU32::new(0);

#[inline(always)]
fn rd(off: usize) -> u32 {
    // SAFETY: RTI MMIO, powered by `Watchdog::new`.
    unsafe { read_volatile((BASE + off) as *const u32) }
}

#[inline(always)]
fn wr(off: usize, v: u32) {
    // SAFETY: as above.
    unsafe { write_volatile((BASE + off) as *mut u32, v) }
}

fn service() {
    wr(WDKEY, WDKEY_FIRST);
    wr(WDKEY, WDKEY_SECOND);
}

/// FIQ: count, run the fail-safe callback and clear the status. The counter
/// is not serviced here: a key written right after an expiry counts as a
/// (start time) violation of its own. The watchdog stays expired until the
/// application services it again.
fn on_fiq() {
    if rd(WDSTATUS) & STATUS_EVENTS == 0 {
        return;
    }
    EXPIRATIONS.fetch_add(1, Ordering::Relaxed);
    let h = HANDLER.load(Ordering::Acquire);
    if h != 0 {
        // SAFETY: only `fn()` values are stored in `HANDLER`.
        let h: fn() = unsafe { core::mem::transmute(h) };
        h();
    }
    wr(WDSTATUS, STATUS_ALL);
}

/// This core's watchdog. See the [module docs](self).
pub struct Watchdog<'d> {
    timeout_us: u32,
    /// Counter value right after a service, in RTI clocks.
    reload: u32,
    _p: PhantomData<&'d mut ()>,
}

impl<'d> Watchdog<'d> {
    /// Power and configure the watchdog; it starts with [`Watchdog::unleash`].
    ///
    /// `on_expire` runs in FIQ context: it must not take locks, use critical
    /// sections shared with other code or wake tasks (pend a software IRQ
    /// instead).
    pub fn new(_peri: Peri<'d, crate::peripherals::WDT>, config: Config, on_expire: fn()) -> Result<Self, Error> {
        tisci::power_on(TISCI_DEV).map_err(Error::Tisci)?;
        let running = rd(DWDCTRL) == DWDCTRL_ENABLE;
        if running {
            // Left running by a previous firmware: keep it alive while it is
            // reconfigured below.
            vim::disable(IRQ);
            service();
        }
        let clk = tisci::get_clock_freq(TISCI_DEV, TISCI_CLK).map_err(Error::Tisci)?;
        let ticks = clk * config.timeout_us as u64 / 1_000_000;
        let steps = ticks >> PRELOAD_SHIFT;
        if steps == 0 || steps > PRELOAD_MAX + 1 {
            return Err(Error::InvalidTimeout);
        }
        let timeout_us = ((steps << PRELOAD_SHIFT) * 1_000_000 / clk) as u32;

        HANDLER.store(on_expire as usize, Ordering::Release);
        EXPIRATIONS.store(0, Ordering::Relaxed);
        wr(WDSTATUS, STATUS_ALL);
        wr(WWDSIZECTRL, config.window.reg());
        wr(DWDPRLD, (steps - 1) as u32);
        wr(WWDRXNCTRL, RXN_INTERRUPT);
        if running {
            // The new settings take effect from this service on.
            service();
            wr(WDSTATUS, STATUS_ALL);
        }
        vim::register_fiq(IRQ, vim::Trigger::Level, FIQ_PRIORITY, on_fiq);
        Ok(Self {
            timeout_us,
            reload: (steps << PRELOAD_SHIFT) as u32,
            _p: PhantomData,
        })
    }

    /// Start the watchdog. It cannot be stopped again (dropping the driver
    /// leaves it running; the next [`Watchdog::new`] resets it).
    pub fn unleash(&mut self) {
        wr(DWDCTRL, DWDCTRL_ENABLE);
    }

    /// Service the watchdog.
    pub fn pet(&mut self) {
        if rd(DWDCNTR) > self.reload {
            // Expired (the counter ran past zero). The service that restarts
            // it is flagged as a violation as well; keep that from reaching
            // the fail-safe handler.
            vim::disable(IRQ);
            service();
            // The violation shows up in the status about 20 RTI clocks
            // (~1 µs) later; wait for it, bounded.
            let t0 = crate::gtc::now();
            while rd(WDSTATUS) & STATUS_EVENTS == 0 && crate::gtc::now() - t0 < RECOVERY_WAIT_GTC {}
            wr(WDSTATUS, STATUS_ALL);
            vim::clear(IRQ);
            vim::enable(IRQ);
        } else {
            service();
        }
    }

    /// Effective timeout.
    pub fn timeout_us(&self) -> u32 {
        self.timeout_us
    }

    /// Current down-counter value, in RTI clocks.
    pub fn counter(&self) -> u32 {
        rd(DWDCNTR)
    }

    /// Number of expirations (or window violations) so far.
    pub fn expirations(&self) -> u32 {
        EXPIRATIONS.load(Ordering::Relaxed)
    }
}
