//! Linux remoteproc control messages over the hardware mailbox.
//!
//! TI's kernel (`ti_k3_r5_remoteproc.c`) stops the core gracefully: it sends
//! `RP_MBOX_SHUTDOWN`, waits up to 5 s for `RP_MBOX_SHUTDOWN_ACK`, then expects
//! the core to be in WFI within 2 ms and halts it. Without this handshake
//! `echo stop > /sys/class/remoteproc/.../state` fails with `-EBUSY` and only a
//! reboot recovers the core.
//!
//! Message values: `drivers/remoteproc/omap_remoteproc.h`.

use core::sync::atomic::{AtomicBool, Ordering};

use crate::chip::{LINUX_MBOX_IRQ, LINUX_MBOX_RX, LINUX_MBOX_TX};
use crate::mailbox::Fifo;
use crate::vim;

pub const RP_MBOX_READY: u32 = 0xFFFF_FF00;
pub const RP_MBOX_PENDING_MSG: u32 = 0xFFFF_FF01;
pub const RP_MBOX_CRASH: u32 = 0xFFFF_FF02;
pub const RP_MBOX_ECHO_REQUEST: u32 = 0xFFFF_FF03;
pub const RP_MBOX_ECHO_REPLY: u32 = 0xFFFF_FF04;
pub const RP_MBOX_ABORT_REQUEST: u32 = 0xFFFF_FF05;
pub const RP_MBOX_SUSPEND_AUTO: u32 = 0xFFFF_FF10;
pub const RP_MBOX_SUSPEND_SYSTEM: u32 = 0xFFFF_FF11;
pub const RP_MBOX_SUSPEND_ACK: u32 = 0xFFFF_FF12;
pub const RP_MBOX_SUSPEND_CANCEL: u32 = 0xFFFF_FF13;
pub const RP_MBOX_SHUTDOWN: u32 = 0xFFFF_FF14;
pub const RP_MBOX_SHUTDOWN_ACK: u32 = 0xFFFF_FF15;

const RX: Fifo = Fifo::new(LINUX_MBOX_RX.0, LINUX_MBOX_RX.1, LINUX_MBOX_RX.2);
const TX: Fifo = Fifo::new(LINUX_MBOX_TX.0, LINUX_MBOX_TX.1, LINUX_MBOX_TX.2);

static IRQ_MODE: AtomicBool = AtomicBool::new(false);

/// Handle the mailbox from an interrupt (called by [`crate::init`]).
pub(crate) fn init_irq() {
    RX.disable_new_msg_irq();
    RX.clear_new_msg_irq();
    // FIQ: the stop request is served even if the application hangs with IRQs disabled.
    vim::register_fiq(LINUX_MBOX_IRQ, vim::Trigger::Level, 0, on_interrupt);
    RX.enable_new_msg_irq();
    IRQ_MODE.store(true, Ordering::Relaxed);
    // The new-message status is an event, not a level: messages that arrived
    // before the interrupt was enabled (Linux sends an echo request right
    // after start) do not raise it again, so drain them now.
    poll_inner();
    // SAFETY: only the mailbox is routed to FIQ.
    unsafe { core::arch::asm!("cpsie f", options(nomem, nostack)) };
}

fn on_interrupt() {
    RX.clear_new_msg_irq();
    poll_inner();
}

/// Process pending messages from Linux. Call it periodically when interrupts
/// are not used (e.g. a bare-metal loop); with [`crate::init`] it also runs
/// from the mailbox FIQ.
///
/// Runs with FIQs masked: reading a message is two register accesses
/// (status, then data), and the mailbox FIQ must not run in between, or one
/// side reads an empty FIFO and the message exchange with Linux breaks
/// (seen as a lost echo reply and a `stop` that times out).
pub fn poll() {
    let cpsr: u32;
    // SAFETY: reads CPSR.
    unsafe { core::arch::asm!("mrs {}, cpsr", out(reg) cpsr, options(nomem, nostack, preserves_flags)) };
    let fiq_enabled = cpsr & (1 << 6) == 0;
    if fiq_enabled {
        // SAFETY: masks FIQ; restored below.
        unsafe { core::arch::asm!("cpsid f", options(nomem, nostack)) };
    }
    poll_inner();
    if fiq_enabled {
        // SAFETY: restores the FIQ mask read above.
        unsafe { core::arch::asm!("cpsie f", options(nomem, nostack)) };
    }
}

fn poll_inner() {
    while let Some(msg) = RX.try_read() {
        match msg {
            RP_MBOX_SHUTDOWN => shutdown(),
            RP_MBOX_ECHO_REQUEST => TX.write_blocking(RP_MBOX_ECHO_REPLY),
            RP_MBOX_SUSPEND_AUTO | RP_MBOX_SUSPEND_SYSTEM => TX.write_blocking(RP_MBOX_SUSPEND_CANCEL),
            m if m < RP_MBOX_READY => crate::rpmsg::on_kick_fiq(),
            _ => {}
        }
    }
}

/// Notify Linux about a vring (message value = its notify ID).
pub fn notify(notifyid: u32) {
    let deadline = crate::gtc::now() + 200 * 1000; // 1 ms
    while !TX.try_write(notifyid) {
        if crate::gtc::now() > deadline {
            return;
        }
    }
}

/// Tell Linux the firmware crashed (logged by the kernel).
pub fn report_crash() {
    let _ = TX.try_write(RP_MBOX_CRASH);
}

/// Acknowledge a shutdown request and park the core in WFI for Linux to halt it.
///
/// Linux checks that the core reached WFI within 2 ms of the ACK. WFI returns
/// immediately while any interrupt is pending, even with IRQs masked in the
/// CPU, so every VIM line is disabled and cleared first.
fn shutdown() -> ! {
    aarch32_cpu::interrupt::disable();
    // SAFETY: masking FIQ; this core never returns to normal execution.
    unsafe { core::arch::asm!("cpsid f", options(nomem, nostack)) };
    RX.disable_new_msg_irq();
    RX.clear_new_msg_irq();
    vim::mask_all();
    crate::println!("remoteproc: shutdown");
    TX.write_blocking(RP_MBOX_SHUTDOWN_ACK);
    loop {
        aarch32_cpu::asm::dsb();
        aarch32_cpu::asm::wfi();
    }
}
