//! EPWM (enhanced PWM) driver: two outputs (A, B) per module sharing one period.
//!
//! Time base in up-count mode: the output goes high at counter zero and low
//! at the compare match, so the duty cycle is `CMPx / (TBPRD + 1)`. Compare
//! values are shadowed and load at counter zero, so updates never glitch.
//! Duty 0 is a (shadowed) software force-low rather than a compare of 0:
//! at the zero that loads a new compare value the match at zero still uses
//! the old one, so dropping a compare to 0 would give one full high period.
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
//! [`Dshot`] drives DShot ESCs from the same modules: one period per bit,
//! with the compare value of the next bit written from an FIQ.
//!
//! Register offsets: TI MCU+ SDK `source/drivers/epwm/v0/hw_pwmss_epwm.h`.
//! The time-base clock of each module is gated in
//! `CTRLMMR_EPWM_TB_CLKEN` (MAIN CTRL_MMR 0x0010_4130); writes to the
//! trip-zone registers need `CTRLMMR_EPWMn_CTRL.EALLOW`.

use core::marker::PhantomData;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use embassy_hal_internal::{Peri, PeripheralType};

use crate::{pinmux, tisci, vim};

const TBCTL: usize = 0x00;
const TBCNT: usize = 0x08;
const TBPRD: usize = 0x0A;
const CMPCTL: usize = 0x0E;
const CMPA: usize = 0x12;
const CMPB: usize = 0x14;
const AQCTLA: usize = 0x16;
const AQCTLB: usize = 0x18;
const AQSFRC: usize = 0x1A;
const AQCSFRC: usize = 0x1C;
/// Action qualifiers: set at zero, clear at compare up (A: CAU, B: CBU).
const AQCTLA_PWM: u16 = 0x0012;
const AQCTLB_PWM: u16 = 0x0102;
/// The same without the set at zero: the output stays low.
const AQCTLA_LOW: u16 = 0x0010;
const AQCTLB_LOW: u16 = 0x0100;
/// AQCSFRC: continuous software force of outputs A and B low. Shadowed
/// (AQSFRC.RLDCSF = 0: loads at counter zero).
const AQCSF_LOW: u16 = 0b0101;
const DBCTL: usize = 0x1E;
const TZCTL: usize = 0x28;
const TZFLG: usize = 0x2C;
const TZCLR: usize = 0x2E;
const TZFRC: usize = 0x30;
/// One-shot trip bit in TZFLG / TZCLR / TZFRC.
const TZ_OST: u16 = 1 << 2;
const ETSEL: usize = 0x32;
const ETPS: usize = 0x34;
const ETCLR: usize = 0x38;
/// ETSEL: interrupt on counter zero (INTSEL = 1) and its enable bit.
const ETSEL_INT_ZERO: u16 = 1;
const ETSEL_INTEN: u16 = 1 << 3;
/// ETINT flag in ETCLR.
const ET_INT: u16 = 1;
const PCCTL: usize = 0x3C;

const CTRL_MMR: usize = 0x0010_0000;
const EPWM_TB_CLKEN: usize = 0x4130;
/// `CTRLMMR_EPWMn_CTRL`; EALLOW unlocks the protected (trip-zone) registers.
const EPWM_CTRL: usize = 0x4140;
const EPWM_CTRL_EALLOW: u32 = 1 << 4;

pub(crate) trait SealedInstance {
    /// Module index (EPWMn).
    const N: u8;
    /// Event-trigger (ETINT) FIQ handler of this module, for [`Dshot`].
    const ETINT_HANDLER: vim::Handler;
}

/// An EPWM module. EPWM2 drives the board fan under Linux on the Gemstone O1.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {}

macro_rules! impl_instance {
    ($($name:ident => $n:literal,)*) => {
        $(
            impl SealedInstance for crate::peripherals::$name {
                const N: u8 = $n;
                const ETINT_HANDLER: vim::Handler = on_etint::<$n>;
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
    /// Shadow of AQCSFRC (forces of outputs held at duty 0).
    force: u16,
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
            base: base(n as usize),
            tbclk: fclk / div,
            period: (counts - 1) as u16,
            force: AQCSF_LOW,
        };
        pwm.w(TBCTL, 3); // freeze while configuring
        pwm.w(TBCNT, 0);
        pwm.w(TBPRD, pwm.period);
        pwm.w(CMPCTL, 0); // shadowed compares, load at zero
        pwm.w(CMPA, 0);
        pwm.w(CMPB, 0);
        pwm.w(AQCTLA, AQCTLA_PWM);
        pwm.w(AQCTLB, AQCTLB_PWM);
        pwm.w(AQSFRC, 0); // software forces load at counter zero
        pwm.w(AQCSFRC, pwm.force);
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
        w(self.base, off, v)
    }

    #[inline(always)]
    fn r(&self, off: usize) -> u16 {
        r(self.base, off)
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
        let (cmp, force) = match ch {
            Channel::A => (CMPA, 0b0001),
            Channel::B => (CMPB, 0b0100),
        };
        // A compare of 0 right after a non-zero one gives one period high
        // (the compare match at zero is lost when the new value loads), so
        // duty 0 forces the output low instead. Both are shadowed and load
        // at the same counter zero.
        let f = if c == 0 {
            self.force | force
        } else {
            self.force & !force
        };
        self.w(cmp, c);
        if f != self.force {
            self.force = f;
            self.w(AQCSFRC, f);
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

#[inline(always)]
const fn base(n: usize) -> usize {
    0x2300_0000 + 0x1_0000 * n
}

#[inline(always)]
fn w(base: usize, off: usize, v: u16) {
    // SAFETY: EPWM MMIO (16-bit registers) of a module powered by `Pwm::new`.
    unsafe { write_volatile((base + off) as *mut u16, v) }
}

#[inline(always)]
fn r(base: usize, off: usize) -> u16 {
    // SAFETY: as in `w`.
    unsafe { read_volatile((base + off) as *const u16) }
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

/// DShot bit rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Speed {
    D150,
    D300,
    D600,
}

impl Speed {
    /// Bit rate in bits per second.
    pub const fn bit_rate(self) -> u32 {
        match self {
            Speed::D150 => 150_000,
            Speed::D300 => 300_000,
            Speed::D600 => 600_000,
        }
    }
}

/// [`Dshot::send`] was called while the previous frame was still on the wire.
/// The new frame was dropped (and counted in [`Dshot::dropped`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Busy;

/// DShot transmitter state of one module, shared with its FIQ handler.
struct DshotState {
    /// Channel A frame in the low half, channel B in the high half.
    frames: AtomicU32,
    /// Next step of the FIQ handler; see `on_etint`.
    step: AtomicU8,
    busy: AtomicBool,
    /// Compare values of a one and a zero bit.
    t1h: AtomicU32,
    t0h: AtomicU32,
    dropped: AtomicU32,
    late: AtomicU32,
}

static DSHOT: [DshotState; 3] = [const {
    DshotState {
        frames: AtomicU32::new(0),
        step: AtomicU8::new(0),
        busy: AtomicBool::new(false),
        t1h: AtomicU32::new(0),
        t0h: AtomicU32::new(0),
        dropped: AtomicU32::new(0),
        late: AtomicU32::new(0),
    }
}; 3];

/// VIM line of the ETINT output of EPWMn.
const fn etint_irq(n: u8) -> u16 {
    36 + n as u16
}

/// FIQ priority of the DShot bit handler: below the watchdog fail-safe (1),
/// above every IRQ, so control-loop work cannot stretch a bit.
const DSHOT_FIQ_PRIORITY: u8 = 2;

/// Steps of `on_etint`: bits 15..0, trailing low period, done.
const STEP_FIRST_BIT: u8 = 0;
const STEP_LOW: u8 = STEP_FIRST_BIT + 16;
const STEP_DONE: u8 = STEP_LOW + 1;

/// Counter-zero handler of a module in DShot mode.
///
/// At each counter zero the compare value written by the previous call has
/// just been loaded into the active register, so this call writes the value
/// for the *next* period: bits 15..0 (MSB first), then it holds the line
/// low for one period that separates frames, then it stops the interrupt.
///
/// Between frames the line is held low by removing the set-at-zero action
/// (AQCTL, not shadowed: effective at once, so from the next zero), never
/// with a compare of 0: at the zero that loads a new compare value the
/// match at zero still uses the old one, so a 0 next to a bit would turn a
/// low period high or swallow the following bit.
///
/// It reads no EPWM register: a read stalls for ~200 ns behind the posted
/// writes.
fn on_etint<const N: usize>() {
    let s = &DSHOT[N];
    let base = base(N);
    w(base, ETCLR, ET_INT);
    let step = s.step.load(Ordering::Relaxed);
    match step {
        STEP_FIRST_BIT => {
            write_bit(s, base, step);
            w(base, AQCTLA, AQCTLA_PWM);
            w(base, AQCTLB, AQCTLB_PWM);
        }
        STEP_LOW => {
            w(base, AQCTLA, AQCTLA_LOW);
            w(base, AQCTLB, AQCTLB_LOW);
        }
        STEP_DONE.. => {
            w(base, ETSEL, ETSEL_INT_ZERO);
            w(base, ETPS, 0); // stop and reset the event counter
            w(base, ETCLR, ET_INT);
            s.busy.store(false, Ordering::Release);
            return;
        }
        _ => write_bit(s, base, step),
    }
    // Another counter zero already passed: this step may have missed its
    // period and the previous bit gone out twice. Stop the frame (the ESC
    // rejects it on the checksum) with the line held low.
    if step < STEP_LOW && vim::is_raw_pending(etint_irq(N as u8)) {
        s.late.fetch_add(1, Ordering::Relaxed);
        w(base, AQCTLA, AQCTLA_LOW);
        w(base, AQCTLB, AQCTLB_LOW);
        s.step.store(STEP_DONE, Ordering::Relaxed);
        return;
    }
    s.step.store(step + 1, Ordering::Relaxed);
}

#[inline(always)]
fn write_bit(s: &DshotState, base: usize, step: u8) {
    let f = s.frames.load(Ordering::Relaxed);
    let (t1, t0) = (
        s.t1h.load(Ordering::Relaxed) as u16,
        s.t0h.load(Ordering::Relaxed) as u16,
    );
    let shift = 15 - (step - STEP_FIRST_BIT);
    let bit = |frame: u32| if (frame >> shift) & 1 != 0 { t1 } else { t0 };
    w(base, CMPA, bit(f));
    w(base, CMPB, bit(f >> 16));
}

/// DShot transmitter on both outputs of an EPWM module.
///
/// Each EPWM period is one bit; the high time encodes it (3/4 of the period
/// for a one, 3/8 for a zero). A FIQ at every counter zero writes the next
/// bit into the shadowed compare registers, which load at the following
/// zero, so bits are glitch-free as long as the FIQ runs within one bit
/// time (3.3 us at DShot300). Frames are sent MSB first and followed by one
/// low bit period; the line idles low.
///
/// The frames are passed ready-made (11-bit value, telemetry bit and
/// checksum): this driver only puts bits on the wire.
///
/// A frame starts at the second counter zero after [`Dshot::send`] (at most
/// two bit times later) and takes 17 bit times (57 us at DShot300).
///
/// The FIQ runs at VIM priority 2, below the [`watchdog`](crate::watchdog)
/// fail-safe. It only writes registers; measured on an AM67A MAIN R5F at
/// 800 MHz with frames sent back to back, one module takes ~1 % of the CPU
/// at DShot300 and ~10 % at DShot600. Two modules take more than twice
/// that (11-30 % at DShot300) when their bit periods are close in phase. [`Dshot::trip_handle`] gives a [`Trip`] for that fail-safe:
/// it forces both outputs low immediately, mid-frame included.
pub struct Dshot<'d> {
    pwm: Pwm<'d>,
    n: u8,
}

impl<'d> Dshot<'d> {
    /// Start a DShot transmitter on EPWMn outputs A and B (idle low).
    pub fn new<T: Instance>(peri: Peri<'d, T>, speed: Speed) -> Result<Self, Error> {
        let n = T::N;
        let pwm = Pwm::new(peri, speed.bit_rate())?;
        let period = pwm.period_counts();
        if period < 16 {
            return Err(Error::BadFrequency);
        }
        let s = &DSHOT[n as usize];
        s.t1h.store(period * 3 / 4, Ordering::Relaxed);
        s.t0h.store(period * 3 / 8, Ordering::Relaxed);
        s.busy.store(false, Ordering::Relaxed);
        // Idle low without a set at zero, over non-zero compares; see `on_etint`.
        pwm.w(AQCTLA, AQCTLA_LOW);
        pwm.w(AQCTLB, AQCTLB_LOW);
        pwm.w(CMPA, (period * 3 / 8) as u16);
        pwm.w(CMPB, (period * 3 / 8) as u16);
        pwm.w(AQCSFRC, 0); // release `Pwm::new`'s duty-0 force
        pwm.w(ETPS, 0); // event counter stopped until `send`
        pwm.w(ETSEL, ETSEL_INT_ZERO);
        pwm.w(ETCLR, ET_INT);
        // ETINT is a pulse per event (the line does not follow ETFLG).
        vim::register_fiq(etint_irq(n), vim::Trigger::Pulse, DSHOT_FIQ_PRIORITY, T::ETINT_HANDLER);
        Ok(Self { pwm, n })
    }

    fn state(&self) -> &'static DshotState {
        &DSHOT[self.n as usize]
    }

    /// Start sending `frames` (`[A, B]`). If the previous frame is still on
    /// the wire, the new one is dropped, counted, and `Err(Busy)` returned:
    /// a frame never changes once started.
    pub fn send(&mut self, frames: [u16; 2]) -> Result<(), Busy> {
        let s = self.state();
        if s.busy.load(Ordering::Acquire) {
            s.dropped.fetch_add(1, Ordering::Relaxed);
            return Err(Busy);
        }
        s.frames
            .store(frames[0] as u32 | (frames[1] as u32) << 16, Ordering::Relaxed);
        s.step.store(0, Ordering::Relaxed);
        s.busy.store(true, Ordering::Release);
        // The event counter was reset while stopped (ETPS = 0), so the first
        // interrupt comes at the next counter zero wherever the counter is
        // now, and bit 15 goes out from the zero after it.
        self.pwm.w(ETCLR, ET_INT);
        self.pwm.w(ETPS, 1); // interrupt on every event
        self.pwm.w(ETSEL, ETSEL_INT_ZERO | ETSEL_INTEN);
        Ok(())
    }

    /// Whether a frame is still being sent.
    pub fn is_busy(&self) -> bool {
        self.state().busy.load(Ordering::Acquire)
    }

    /// Frames dropped by [`Dshot::send`] because the previous one was busy.
    pub fn dropped(&self) -> u32 {
        self.state().dropped.load(Ordering::Relaxed)
    }

    /// Frames cut short because the FIQ ran too late to write a bit.
    pub fn late(&self) -> u32 {
        self.state().late.load(Ordering::Relaxed)
    }

    /// Bit period in time-base counts.
    pub fn bit_counts(&self) -> u32 {
        self.pwm.period_counts()
    }

    /// Time-base clock in Hz.
    pub fn tbclk(&self) -> u32 {
        self.pwm.tbclk()
    }

    /// A handle that forces both outputs low; see [`Pwm::trip_handle`].
    pub fn trip_handle(&self) -> Trip {
        self.pwm.trip_handle()
    }

    /// Whether the outputs are held low by a trip.
    pub fn is_tripped(&self) -> bool {
        self.pwm.is_tripped()
    }

    /// Release a trip. Frames sent from now on reach the wire again.
    pub fn clear_trip(&mut self) {
        self.pwm.clear_trip();
    }
}

impl Drop for Dshot<'_> {
    fn drop(&mut self) {
        vim::disable(etint_irq(self.n));
        self.pwm.w(ETSEL, 0);
        self.pwm.w(ETPS, 0);
        self.pwm.w(ETCLR, ET_INT);
        self.pwm.w(AQCTLA, AQCTLA_LOW);
        self.pwm.w(AQCTLB, AQCTLB_LOW);
        self.state().busy.store(false, Ordering::Release);
    }
}
