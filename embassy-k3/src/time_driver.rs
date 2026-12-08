//! `embassy-time` driver.
//!
//! - Time base: GTC, 200 MHz, 64 bit, always on -> 1 tick = 5 ns, never wraps.
//! - Alarm: one DMTimer (25 MHz) in one-shot mode, overflow interrupt.

use core::cell::{Cell, RefCell};
use core::task::Waker;

use critical_section::{CriticalSection, Mutex};
use embassy_time_driver::{Driver, TICK_HZ};
use embassy_time_queue_utils::Queue;

use crate::chip::{DMTIMER_HZ, GTC_HZ};
use crate::dmtimer::{DmTimer, Instance};
use crate::{gtc, vim};

const _: () = assert!(TICK_HZ == GTC_HZ, "enable embassy-time tick-hz-200_000_000");
const GTC_PER_TIMER_TICK: u64 = GTC_HZ / DMTIMER_HZ; // 8

struct K3TimeDriver {
    timer: Mutex<Cell<Option<DmTimer>>>,
    queue: Mutex<RefCell<Queue>>,
}

embassy_time_driver::time_driver_impl!(static DRIVER: K3TimeDriver = K3TimeDriver {
    timer: Mutex::new(Cell::new(None)),
    queue: Mutex::new(RefCell::new(Queue::new())),
});

#[cfg(feature = "time-driver-timer0")]
const INSTANCE: Instance = Instance::Timer0;
#[cfg(feature = "time-driver-timer1")]
const INSTANCE: Instance = Instance::Timer1;
#[cfg(feature = "time-driver-timer2")]
const INSTANCE: Instance = Instance::Timer2;
#[cfg(feature = "time-driver-timer3")]
const INSTANCE: Instance = Instance::Timer3;
#[cfg(feature = "time-driver-timer4")]
const INSTANCE: Instance = Instance::Timer4;
#[cfg(feature = "time-driver-timer5")]
const INSTANCE: Instance = Instance::Timer5;
#[cfg(feature = "time-driver-timer6")]
const INSTANCE: Instance = Instance::Timer6;
#[cfg(feature = "time-driver-timer7")]
const INSTANCE: Instance = Instance::Timer7;

/// VIM priority of the alarm interrupt. Priority 0 is left to the
/// application's hard real-time interrupts (e.g. a control loop
/// [`PeriodicTimer`](crate::timer::PeriodicTimer)); the alarm may be delayed
/// by them, never the other way round.
const IRQ_PRIORITY: u8 = 1;

pub(crate) fn init() {
    let instance = INSTANCE;
    if let Err(e) = crate::tisci::power_on(crate::tisci::dev::TIMER[instance as usize]) {
        panic!("time driver: cannot power DMTimer{}: {:?}", instance as u8, e);
    }
    let timer = DmTimer::new(instance);
    timer.stop();
    critical_section::with(|cs| DRIVER.timer.borrow(cs).set(Some(timer)));
    vim::register(timer.irq(), vim::Trigger::Level, IRQ_PRIORITY, on_interrupt);
}

fn on_interrupt() {
    critical_section::with(|cs| {
        if let Some(t) = DRIVER.timer.borrow(cs).get() {
            t.clear_overflow();
        }
        DRIVER.rearm(cs);
    });
}

impl K3TimeDriver {
    /// Program the alarm for `at`. Returns `false` if `at` has already passed.
    fn set_alarm(&self, cs: CriticalSection, at: u64) -> bool {
        let Some(t) = self.timer.borrow(cs).get() else {
            return true;
        };
        if at == u64::MAX {
            t.stop();
            return true;
        }
        let now = self.now();
        if at <= now {
            t.stop();
            return false;
        }
        // Round up so the alarm never fires early; long delays are split.
        let ticks = (at - now).div_ceil(GTC_PER_TIMER_TICK).min(u32::MAX as u64 / 2) as u32;
        t.start_oneshot(ticks);
        true
    }

    fn rearm(&self, cs: CriticalSection) {
        let mut queue = self.queue.borrow(cs).borrow_mut();
        let mut next = queue.next_expiration(self.now());
        while !self.set_alarm(cs, next) {
            next = queue.next_expiration(self.now());
        }
    }
}

impl Driver for K3TimeDriver {
    fn now(&self) -> u64 {
        gtc::now()
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            let changed = self.queue.borrow(cs).borrow_mut().schedule_wake(at, waker);
            if changed {
                self.rearm(cs);
            }
        });
    }
}
