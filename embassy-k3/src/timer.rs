//! Periodic hardware-timer interrupt for hard real-time loops.
//!
//! [`PeriodicTimer`] runs a plain `fn()` from a DMTimer overflow interrupt at
//! a fixed rate, outside any executor. It is meant for control loops that must
//! not depend on task scheduling, e.g. "read the IMU, run one controller step,
//! write the motor outputs" at 1 kHz.
//!
//! Priorities: VIM priority 0 is the highest. The HAL's own interrupts use 1
//! or lower (the `embassy-time` alarm uses 1), so a timer at priority 0 is
//! never preempted by another IRQ; only FIQs (the remoteproc mailbox, a few
//! µs) can interrupt it. Lower-priority IRQs and executors run in the time
//! the handler leaves free.
//!
//! An *overrun* is counted when the next period starts before the handler
//! has returned. The interrupt then fires again right away, so no period is
//! skipped silently, but the loop runs late.
//!
//! ```ignore
//! fn control_step() { /* read sensors, compute, write outputs */ }
//!
//! let p = embassy_k3::init(Default::default());
//! let mut cfg = timer::Config::default();
//! cfg.frequency = 1000;
//! let tick = PeriodicTimer::new(p.TIMER3, cfg, control_step).unwrap();
//! // ... later: tick.overruns()
//! ```

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use embassy_hal_internal::{Peri, PeripheralType};

use crate::chip::DMTIMER_HZ;
use crate::dmtimer::{self, DmTimer};
use crate::{tisci, vim};

/// Errors from [`PeriodicTimer::new`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// TISCI could not power the timer.
    Power(tisci::Error),
    /// The frequency is 0 or above the timer clock.
    InvalidFrequency,
}

/// [`PeriodicTimer`] configuration.
#[non_exhaustive]
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Interrupt rate in Hz. The period is rounded to the 25 MHz timer clock
    /// (40 ns); [`PeriodicTimer::period_ns`] returns the exact value.
    pub frequency: u32,
    /// VIM priority, 0 (highest) to 15.
    pub priority: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: 1000,
            priority: 0,
        }
    }
}

struct State {
    handler: AtomicUsize,
    overruns: AtomicU32,
}

impl State {
    const fn new() -> Self {
        Self {
            handler: AtomicUsize::new(0),
            overruns: AtomicU32::new(0),
        }
    }
}

pub(crate) struct Info {
    instance: dmtimer::Instance,
    state: &'static State,
    on_irq: fn(),
}

pub(crate) trait SealedInstance {
    fn info() -> &'static Info;
}

/// A DMTimer usable as [`PeriodicTimer`].
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {}

macro_rules! impl_one {
    ($name:ident, $inst:ident) => {
        impl SealedInstance for crate::peripherals::$name {
            fn info() -> &'static Info {
                static STATE: State = State::new();
                fn on_irq() {
                    handle_irq(<crate::peripherals::$name as SealedInstance>::info());
                }
                static INFO: Info = Info {
                    instance: dmtimer::Instance::$inst,
                    state: &STATE,
                    on_irq,
                };
                &INFO
            }
        }
        impl Instance for crate::peripherals::$name {}
    };
}

#[cfg(not(feature = "time-driver-timer0"))]
impl_one!(TIMER0, Timer0);
#[cfg(not(feature = "time-driver-timer1"))]
impl_one!(TIMER1, Timer1);
#[cfg(not(feature = "time-driver-timer2"))]
impl_one!(TIMER2, Timer2);
#[cfg(not(feature = "time-driver-timer3"))]
impl_one!(TIMER3, Timer3);
#[cfg(not(feature = "time-driver-timer4"))]
impl_one!(TIMER4, Timer4);
#[cfg(not(feature = "time-driver-timer5"))]
impl_one!(TIMER5, Timer5);
#[cfg(not(feature = "time-driver-timer6"))]
impl_one!(TIMER6, Timer6);
#[cfg(not(feature = "time-driver-timer7"))]
impl_one!(TIMER7, Timer7);

fn handle_irq(info: &Info) {
    let t = DmTimer::new(info.instance);
    t.clear_overflow();
    let h = info.state.handler.load(Ordering::Acquire);
    if h != 0 {
        // SAFETY: only `fn()` values are stored in `handler`.
        let h: fn() = unsafe { core::mem::transmute(h) };
        h();
    }
    // The next period already started while the handler ran.
    if t.overflow_pending() {
        info.state.overruns.fetch_add(1, Ordering::Relaxed);
    }
}

/// Calls a function from a timer interrupt at a fixed rate. Stops on drop.
pub struct PeriodicTimer<'d> {
    info: &'static Info,
    ticks: u32,
    _p: PhantomData<&'d mut ()>,
}

impl<'d> PeriodicTimer<'d> {
    /// Power the timer, register `handler` and start it.
    ///
    /// `handler` runs in interrupt context with IRQs of higher priority
    /// enabled; it must not block on anything an executor provides.
    pub fn new<T: Instance>(_peri: Peri<'d, T>, config: Config, handler: fn()) -> Result<Self, Error> {
        if config.frequency == 0 || config.frequency as u64 > DMTIMER_HZ {
            return Err(Error::InvalidFrequency);
        }
        let info = T::info();
        tisci::power_on(tisci::dev::TIMER[info.instance as usize]).map_err(Error::Power)?;
        let t = DmTimer::new(info.instance);
        t.stop();
        info.state.handler.store(handler as usize, Ordering::Release);
        info.state.overruns.store(0, Ordering::Relaxed);
        let ticks = (DMTIMER_HZ / config.frequency as u64) as u32;
        vim::register(t.irq(), vim::Trigger::Level, config.priority, info.on_irq);
        t.start_periodic(ticks);
        Ok(Self {
            info,
            ticks,
            _p: PhantomData,
        })
    }

    /// Exact period in nanoseconds.
    pub fn period_ns(&self) -> u64 {
        self.ticks as u64 * 1_000_000_000 / DMTIMER_HZ
    }

    /// Number of periods that started before the handler of the previous one
    /// had returned.
    pub fn overruns(&self) -> u32 {
        self.info.state.overruns.load(Ordering::Relaxed)
    }
}

impl Drop for PeriodicTimer<'_> {
    fn drop(&mut self) {
        let t = DmTimer::new(self.info.instance);
        vim::disable(t.irq());
        t.stop();
        self.info.state.handler.store(0, Ordering::Release);
    }
}
