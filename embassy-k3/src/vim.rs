//! VIM - Vectored Interrupt Manager of the R5F subsystem.
//!
//! Used in non-vectored mode: every IRQ enters the CPU through the IRQ
//! exception vector, the handler reads the active interrupt number from the
//! VIM and dispatches through a handler table.
//!
//! IRQ handlers run with IRQs re-enabled, so a higher-priority line (lower
//! number, 0..15) preempts a running lower-priority handler. Lines routed to
//! FIQ (see [`register_fiq`]) preempt everything.
//!
//! Register offsets: TI MCU+ SDK `source/kernel/nortos/dpl/r5/HwiP_armv7r_vim.h`.

use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicUsize, Ordering};

use crate::chip::{VIM_BASE, VIM_NUM_IRQS};

const IRQVEC: usize = 0x18;
const FIQVEC: usize = 0x1C;
const ACTIRQ: usize = 0x20;
const ACTFIQ: usize = 0x24;

const fn group(irq: usize) -> usize {
    ((irq >> 5) & 0xF) * 0x20
}
const fn raw(irq: usize) -> usize {
    0x400 + group(irq)
}
const fn sts(irq: usize) -> usize {
    0x404 + group(irq)
}
const fn int_en(irq: usize) -> usize {
    0x408 + group(irq)
}
const fn int_dis(irq: usize) -> usize {
    0x40C + group(irq)
}
const fn int_map(irq: usize) -> usize {
    0x418 + group(irq)
}
const fn int_type(irq: usize) -> usize {
    0x41C + group(irq)
}
const fn int_pri(irq: usize) -> usize {
    0x1000 + irq * 4
}

const fn bit(irq: usize) -> u32 {
    1 << (irq & 31)
}

#[inline(always)]
fn read(offset: usize) -> u32 {
    // SAFETY: VIM registers are core-private MMIO.
    unsafe { read_volatile((VIM_BASE + offset) as *const u32) }
}

#[inline(always)]
fn write(offset: usize, value: u32) {
    // SAFETY: VIM registers are core-private MMIO.
    unsafe { write_volatile((VIM_BASE + offset) as *mut u32, value) }
}

/// Interrupt trigger type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trigger {
    /// Level-sensitive (most peripherals, including DMTimer).
    Level,
    /// Pulse / edge.
    Pulse,
}

/// An interrupt handler.
pub type Handler = fn();

static HANDLERS: [AtomicUsize; VIM_NUM_IRQS] = [const { AtomicUsize::new(0) }; VIM_NUM_IRQS];

/// Reset the VIM: all lines disabled, cleared, level-triggered, routed to IRQ,
/// lowest priority.
pub fn init() {
    for irq in 0..VIM_NUM_IRQS {
        write(int_pri(irq), 0xF);
    }
    for g in 0..VIM_NUM_IRQS / 32 {
        let irq = g * 32;
        write(int_dis(irq), 0xFFFF_FFFF);
        write(sts(irq), 0xFFFF_FFFF);
        write(int_type(irq), 0);
        write(int_map(irq), 0);
    }
    // Acknowledge anything left over from a previous run of the core.
    let _ = read(IRQVEC);
    write(IRQVEC, 0);
}

/// Disable every interrupt line and clear all pending state, so that a
/// following WFI really idles the core (used before handing the core back to Linux).
pub fn mask_all() {
    for g in 0..VIM_NUM_IRQS / 32 {
        let irq = g * 32;
        write(int_dis(irq), 0xFFFF_FFFF);
        write(sts(irq), 0xFFFF_FFFF);
    }
    let _ = read(IRQVEC);
    write(IRQVEC, 0);
    let _ = read(FIQVEC);
    write(FIQVEC, 0);
}

/// Register `handler` for `irq`, configure it and enable it.
pub fn register(irq: u16, trigger: Trigger, priority: u8, handler: Handler) {
    register_inner(irq, trigger, priority, handler, false);
}

/// Like [`register`], but route the line to FIQ.
///
/// FIQs are not masked by `critical_section` (which only sets CPSR.I), so a
/// FIQ handler runs even while the application is stuck with IRQs disabled.
/// FIQ handlers must not take locks shared with other code.
pub fn register_fiq(irq: u16, trigger: Trigger, priority: u8, handler: Handler) {
    register_inner(irq, trigger, priority, handler, true);
}

fn register_inner(irq: u16, trigger: Trigger, priority: u8, handler: Handler, fiq: bool) {
    let irq = irq as usize;
    assert!(irq < VIM_NUM_IRQS);
    disable(irq as u16);
    HANDLERS[irq].store(handler as usize, Ordering::Release);
    critical_section::with(|_| {
        let t = read(int_type(irq));
        write(
            int_type(irq),
            match trigger {
                Trigger::Level => t & !bit(irq),
                Trigger::Pulse => t | bit(irq),
            },
        );
        let m = read(int_map(irq));
        write(int_map(irq), if fiq { m | bit(irq) } else { m & !bit(irq) });
    });
    write(int_pri(irq), (priority & 0xF) as u32);
    clear(irq as u16);
    enable(irq as u16);
}

/// Enable an interrupt line.
pub fn enable(irq: u16) {
    write(int_en(irq as usize), bit(irq as usize));
}

/// Disable an interrupt line.
pub fn disable(irq: u16) {
    write(int_dis(irq as usize), bit(irq as usize));
}

/// Trigger a (pulse-type) interrupt line from software.
pub fn pend(irq: u16) {
    write(raw(irq as usize), bit(irq as usize));
}

/// Clear the pending status of an interrupt line.
pub fn clear(irq: u16) {
    write(sts(irq as usize), bit(irq as usize));
}

/// Raw (unmasked) pending state of an interrupt line.
pub fn is_raw_pending(irq: u16) -> bool {
    read(raw(irq as usize)) & bit(irq as usize) != 0
}

fn is_pulse(irq: usize) -> bool {
    read(int_type(irq)) & bit(irq) != 0
}

/// IRQ entry: call from the IRQ exception handler, with IRQs masked.
///
/// The `rt` feature does this; call it yourself only with your own start-up code.
pub fn on_irq() {
    dispatch(IRQVEC, ACTIRQ, true);
}

/// FIQ entry: call from the FIQ exception handler, with FIQs and IRQs masked.
///
/// The `rt` feature does this; call it yourself only with your own start-up code.
pub fn on_fiq() {
    dispatch(FIQVEC, ACTFIQ, false);
}

fn dispatch(vec: usize, act: usize, nest: bool) {
    // Reading the vector register latches the prioritisation logic in non-vectored mode.
    let _ = read(vec);
    let active = read(act);
    if active & 0x8000_0000 == 0 {
        // Spurious (e.g. a level source deasserted before ACTIRQ was read).
        // The vector read above still latched the prioritisation logic, so it
        // must be acknowledged or lower-priority lines stay blocked.
        write(vec, 0);
        return;
    }
    let irq = (active as usize) & (VIM_NUM_IRQS - 1);
    let pulse = is_pulse(irq);
    if pulse {
        write(sts(irq), bit(irq));
    }

    let h = HANDLERS[irq].load(Ordering::Acquire);
    if h != 0 {
        // SAFETY: only `Handler` values are ever stored.
        let h: Handler = unsafe { core::mem::transmute(h) };
        if nest {
            // Allow higher-priority IRQs while this handler runs. The VIM only
            // presents IRQs of higher priority until this one is acknowledged
            // (write to IRQVEC below); aarch32-rt saves IRQ state on the SYS
            // stack, so nesting is safe.
            // SAFETY: see above.
            unsafe { aarch32_cpu::interrupt::enable() };
            h();
            aarch32_cpu::interrupt::disable();
        } else {
            h();
        }
    } else {
        disable(irq as u16);
    }

    if !pulse {
        write(sts(irq), bit(irq));
    }
    write(vec, irq as u32);
}
