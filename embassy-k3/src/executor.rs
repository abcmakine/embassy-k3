// SPDX-License-Identifier: Apache-2.0
//! Executors for the R5F: a thread-mode executor and priority-based interrupt
//! executors.
//!
//! `embassy-executor`'s `platform-cortex-ar` only offers a thread executor.
//! This module provides the platform (`__pender`) itself, so use
//! `embassy-executor` **without** a `platform-*` feature.
//!
//! - [`Executor`] runs in the main loop and sleeps with WFE (lowest priority).
//! - [`InterruptExecutor`] runs its tasks inside a software-triggered VIM
//!   interrupt. It preempts the thread executor and any interrupt executor of
//!   lower priority (VIM priority 0 = highest, 15 = lowest), because the IRQ
//!   path re-enables interrupts while a handler runs (see [`crate::vim`]).
//!
//! Typical flight-controller layout: control loop in a high-priority
//! interrupt executor, telemetry/logging/IPC in the thread executor.

use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, Ordering};

use embassy_executor::{raw, SendSpawner, Spawner};

use crate::vim;

const THREAD_PENDER: usize = usize::MAX;

/// VIM lines with no hardware source on the MAIN R5F
/// (gaps in `cslr_intr_r5fss0_core0.h`), usable as software interrupts.
pub const SOFT_IRQ: [u16; 5] = [101, 102, 127, 148, 253];

#[unsafe(export_name = "__pender")]
fn __pender(context: *mut ()) {
    let c = context as usize;
    if c == THREAD_PENDER {
        aarch32_cpu::asm::sev();
    } else {
        vim::pend(c as u16);
    }
}

/// Thread-mode executor: polls its tasks, then sleeps with WFE until an
/// interrupt or a wake-up (SEV) arrives.
pub struct Executor {
    inner: raw::Executor,
    not_send: PhantomData<*mut ()>,
}

impl Executor {
    /// Create a new executor.
    pub fn new() -> Self {
        Self {
            inner: raw::Executor::new(THREAD_PENDER as *mut ()),
            not_send: PhantomData,
        }
    }

    /// Spawn the initial task(s) with `init`, then run forever.
    pub fn run(&'static mut self, init: impl FnOnce(Spawner)) -> ! {
        init(self.inner.spawner());
        loop {
            // SAFETY: `poll` is only called from this thread.
            unsafe { self.inner.poll() };
            aarch32_cpu::asm::wfe();
        }
    }
}

impl Default for Executor {
    fn default() -> Self {
        Self::new()
    }
}

/// Executor that runs its tasks in a software interrupt.
///
/// ```ignore
/// static HIGH: InterruptExecutor = InterruptExecutor::new();
/// fn high_irq() { unsafe { HIGH.on_interrupt() } }
///
/// let spawner = HIGH.start(SOFT_IRQ[0], 2, high_irq);
/// spawner.spawn(control_loop().unwrap());
/// ```
pub struct InterruptExecutor {
    started: AtomicBool,
    executor: UnsafeCell<MaybeUninit<raw::Executor>>,
}

// SAFETY: the inner executor is only touched from its interrupt after `start`.
unsafe impl Send for InterruptExecutor {}
unsafe impl Sync for InterruptExecutor {}

impl InterruptExecutor {
    /// Create a new, not yet started, executor.
    pub const fn new() -> Self {
        Self {
            started: AtomicBool::new(false),
            executor: UnsafeCell::new(MaybeUninit::uninit()),
        }
    }

    /// Poll the executor. Call it from the interrupt handler passed to [`start`](Self::start).
    ///
    /// # Safety
    /// Only call it from that interrupt handler.
    pub unsafe fn on_interrupt(&'static self) {
        if !self.started.load(Ordering::Acquire) {
            return;
        }
        // SAFETY: initialised in `start` before `started` was set.
        let executor = unsafe { (*self.executor.get()).assume_init_ref() };
        // SAFETY: only polled from its own interrupt, which does not nest with itself.
        unsafe { executor.poll() };
    }

    /// Start the executor on software interrupt `irq` with VIM `priority`
    /// (0 = highest, 15 = lowest). `handler` must call [`on_interrupt`](Self::on_interrupt).
    pub fn start(&'static self, irq: u16, priority: u8, handler: vim::Handler) -> SendSpawner {
        if self.started.swap(true, Ordering::AcqRel) {
            panic!("InterruptExecutor::start called twice");
        }
        // SAFETY: first and only initialisation (guarded by `started`).
        unsafe { (*self.executor.get()).write(raw::Executor::new(irq as usize as *mut ())) };
        // SAFETY: just initialised.
        let executor = unsafe { (*self.executor.get()).assume_init_ref() };
        vim::register(irq, vim::Trigger::Pulse, priority, handler);
        vim::pend(irq);
        executor.spawner().make_send()
    }
}

impl Default for InterruptExecutor {
    fn default() -> Self {
        Self::new()
    }
}
