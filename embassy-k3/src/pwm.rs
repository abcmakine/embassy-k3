//! EPWM (enhanced PWM) driver: two outputs (A, B) per module sharing one period.
//!
//! Time base in up-count mode: the output goes high at counter zero and low
//! at the compare match, so the duty cycle is `CMPx / (TBPRD + 1)`. Compare
//! values are shadowed and load at counter zero, so updates never glitch.
//!
//! Emergency stop: [`Pwm::trip`] (or a [`Trip`] handle, usable from an FIQ
//! such as the [`watchdog`](crate::watchdog) fail-safe) forces both outputs
//! low through the trip-zone one-shot trip, with a single register write.
//! The trip latches, overriding any duty cycle, until [`Pwm::clear_trip`].
//!
//! ```ignore
//! // `OnceLock::try_get` is a plain atomic load: safe in an FIQ.
//! static MOTORS: OnceLock<[pwm::Trip; 2]> = OnceLock::new();
//! fn fail_safe() {
//!     if let Some(m) = MOTORS.try_get() { m.iter().for_each(|t| t.trip()); }
//! }
//! let _ = MOTORS.init([pwm0.trip_handle(), pwm1.trip_handle()]);
//! let wdt = Watchdog::new(p.WDT, cfg, fail_safe)?;
//! ```
//!
//! Register offsets: TI MCU+ SDK `source/drivers/epwm/v0/hw_pwmss_epwm.h`.
//! The time-base clock of each module is gated in
//! `CTRLMMR_EPWM_TB_CLKEN` (MAIN CTRL_MMR 0x0010_4130); writes to the
//! trip-zone registers need `CTRLMMR_EPWMn_CTRL.EALLOW`.

use core::marker::PhantomData;
use core::ptr::{read_volatile, write_volatile};

use embassy_hal_internal::{Peri, PeripheralType};

use crate::{pinmux, tisci};

const TBCTL: usize = 0x00;
const TBCNT: usize = 0x08;
const TBPRD: usize = 0x0A;
const CMPCTL: usize = 0x0E;
const CMPA: usize = 0x12;
const CMPB: usize = 0x14;
const AQCTLA: usize = 0x16;
const AQCTLB: usize = 0x18;
const AQCSFRC: usize = 0x1C;
const DBCTL: usize = 0x1E;
const TZCTL: usize = 0x28;
const TZFLG: usize = 0x2C;
const TZCLR: usize = 0x2E;
const TZFRC: usize = 0x30;
/// One-shot trip bit in TZFLG / TZCLR / TZFRC.
const TZ_OST: u16 = 1 << 2;
const ETSEL: usize = 0x32;
const PCCTL: usize = 0x3C;

const CTRL_MMR: usize = 0x0010_0000;
const EPWM_TB_CLKEN: usize = 0x4130;
/// `CTRLMMR_EPWMn_CTRL`; EALLOW unlocks the protected (trip-zone) registers.
const EPWM_CTRL: usize = 0x4140;
const EPWM_CTRL_EALLOW: u32 = 1 << 4;

pub(crate) trait SealedInstance {
    /// Module index (EPWMn).
    const N: u8;
}

/// An EPWM module. EPWM2 drives the board fan under Linux on the Gemstone O1.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {}

macro_rules! impl_instance {
    ($($name:ident => $n:literal,)*) => {
        $(
            impl SealedInstance for crate::peripherals::$name {
                const N: u8 = $n;
            }
            impl Instance for crate::peripherals::$name {}
        )*
    };
}

impl_instance! {
    EPWM0 => 0,
    EPWM1 => 1,
    EPWM2 => 2,
}

/// Output channel of a module.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    A,
    B,
}

/// PWM errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Power(tisci::Error),
    /// Frequency outside what the time base can produce.
    BadFrequency,
}

/// An EPWM module running in up-count mode.
pub struct Pwm<'d> {
    _p: PhantomData<&'d mut ()>,
    base: usize,
    tbclk: u32,
    period: u16,
}

impl<'d> Pwm<'d> {
    /// Power the module, enable its time-base clock and start it at `freq_hz`
    /// with both outputs low (duty 0).
    pub fn new<T: Instance>(_peri: Peri<'d, T>, freq_hz: u32) -> Result<Self, Error> {
        let n = T::N;
        let dev = tisci::dev::EPWM[n as usize];
        tisci::power_on(dev).map_err(Error::Power)?;
        let fclk = tisci::get_clock_freq(dev, 0)
            .ok()
            .filter(|&f| f != 0)
            .unwrap_or(250_000_000) as u32;

        // Smallest prescaler (best resolution) whose period fits in 16 bits.
        const HSP: [u32; 8] = [1, 2, 4, 6, 8, 10, 12, 14];
        let mut best = None;
        for clkdiv in 0..8u32 {
            for (hsp_code, hsp) in HSP.iter().enumerate() {
                let div = (1 << clkdiv) * hsp;
                let counts = (fclk / div + freq_hz / 2) / freq_hz.max(1);
                if (2..=65536).contains(&counts) && best.is_none_or(|(d, _, _, _)| div < d) {
                    best = Some((div, clkdiv, hsp_code as u32, counts));
                }
            }
        }
        let (div, clkdiv, hsp_code, counts) = best.ok_or(Error::BadFrequency)?;

        // Enable this module's time-base clock (shared register: read-modify-write)
        // and write access to its trip-zone registers.
        pinmux::unlock_partition1(CTRL_MMR);
        critical_section::with(|_| {
            let r = (CTRL_MMR + EPWM_TB_CLKEN) as *mut u32;
            let ctrl = (CTRL_MMR + EPWM_CTRL + 4 * n as usize) as *mut u32;
            // SAFETY: CTRL_MMR registers, unlocked above.
            unsafe {
                write_volatile(r, read_volatile(r) | (1 << n));
                write_volatile(ctrl, read_volatile(ctrl) | EPWM_CTRL_EALLOW);
            }
        });

        let pwm = Self {
            _p: PhantomData,
            base: 0x2300_0000 + 0x1_0000 * n as usize,
            tbclk: fclk / div,
            period: (counts - 1) as u16,
        };
        pwm.w(TBCTL, 3); // freeze while configuring
        pwm.w(TBCNT, 0);
        pwm.w(TBPRD, pwm.period);
        pwm.w(CMPCTL, 0); // shadowed compares, load at zero
        pwm.w(CMPA, 0);
        pwm.w(CMPB, 0);
        pwm.w(AQCTLA, 0x0012); // ZRO: set, CAU: clear
        pwm.w(AQCTLB, 0x0102); // ZRO: set, CBU: clear
        pwm.w(AQCSFRC, 0);
        pwm.w(DBCTL, 0);
        pwm.w(PCCTL, 0);
        pwm.w(ETSEL, 0);
        pwm.w(TZCTL, 0x000A); // on a trip, force A and B low
        pwm.w(TZCLR, TZ_OST | 1); // clear a trip left by a previous firmware
        // Up-count, shadowed period, sync-out disabled, free run in debug.
        let tbctl = (3 << 14) | (clkdiv as u16) << 10 | (hsp_code as u16) << 7 | (3 << 4);
        pwm.w(TBCTL, tbctl);
        Ok(pwm)
    }

    #[inline(always)]
    fn w(&self, off: usize, v: u16) {
        // SAFETY: EPWM MMIO (16-bit registers).
        unsafe { write_volatile((self.base + off) as *mut u16, v) }
    }

    #[inline(always)]
    fn r(&self, off: usize) -> u16 {
        // SAFETY: EPWM MMIO (16-bit registers).
        unsafe { read_volatile((self.base + off) as *const u16) }
    }

    /// Time-base clock in Hz (compare resolution = 1 / tbclk).
    pub fn tbclk(&self) -> u32 {
        self.tbclk
    }

    /// Period in time-base counts.
    pub fn period_counts(&self) -> u32 {
        self.period as u32 + 1
    }

    /// Current counter, for diagnostics.
    pub fn counter(&self) -> u16 {
        self.r(TBCNT)
    }

    /// Set the duty cycle in time-base counts (0 = always low, >= period = always high).
    pub fn set_duty_counts(&mut self, ch: Channel, counts: u32) {
        let c = counts.min(self.period as u32 + 1) as u16;
        match ch {
            Channel::A => self.w(CMPA, c),
            Channel::B => self.w(CMPB, c),
        }
    }

    /// Set the duty cycle as a fraction 0.0..=1.0.
    pub fn set_duty(&mut self, ch: Channel, duty: f32) {
        let d = duty.clamp(0.0, 1.0);
        self.set_duty_counts(ch, (d * self.period_counts() as f32 + 0.5) as u32);
    }

    /// Force both outputs low now (one-shot trip). Latches until
    /// [`Pwm::clear_trip`]; duty-cycle updates take effect only after that.
    pub fn trip(&mut self) {
        self.trip_handle().trip();
    }

    /// Whether the outputs are held low by a trip.
    pub fn is_tripped(&self) -> bool {
        self.trip_handle().is_tripped()
    }

    /// Release a trip: the outputs follow the duty cycle again from the next
    /// period. Set safe duty cycles before calling this.
    pub fn clear_trip(&mut self) {
        self.w(TZCLR, TZ_OST | 1);
    }

    /// A copyable handle that can only trip this module, e.g. to keep in a
    /// `static` for a fail-safe handler.
    pub fn trip_handle(&self) -> Trip {
        Trip { base: self.base }
    }

    /// Set the high time in microseconds (servo / ESC pulses, e.g. 1000..2000 us).
    pub fn set_pulse_us(&mut self, ch: Channel, us: u32) {
        let counts = (self.tbclk as u64 * us as u64 / 1_000_000) as u32;
        self.set_duty_counts(ch, counts);
    }
}

/// Trips one EPWM module (forces its outputs low). Lock-free: one register
/// write, so it may be used from any context, including FIQs. Obtained from
/// [`Pwm::trip_handle`].
#[derive(Clone, Copy, Debug)]
pub struct Trip {
    base: usize,
}

impl Trip {
    /// Force both outputs low; see [`Pwm::trip`].
    #[inline]
    pub fn trip(&self) {
        // SAFETY: EPWM MMIO of a module configured by `Pwm::new`; TZFRC is
        // write-one-to-set, so concurrent writers cannot clobber each other.
        unsafe { write_volatile((self.base + TZFRC) as *mut u16, TZ_OST) }
    }

    /// Whether the module is tripped.
    #[inline]
    pub fn is_tripped(&self) -> bool {
        // SAFETY: as above, read-only.
        unsafe { read_volatile((self.base + TZFLG) as *const u16) & TZ_OST != 0 }
    }
}
