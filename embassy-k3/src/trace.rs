// SPDX-License-Identifier: Apache-2.0
//! Text log into the remoteproc trace buffer.
//!
//! Linux reads it as a NUL-terminated string:
//! `sudo cat /sys/kernel/debug/remoteproc/remoteprocN/trace0`.
//! When the buffer is full it starts over from the beginning.

use core::fmt;
use core::ptr::{addr_of_mut, write_volatile};
use core::sync::atomic::{AtomicUsize, Ordering};

use crate::layout;

const SIZE: usize = layout::TRACE_BUF_SIZE as usize;

#[unsafe(link_section = ".trace_buffer")]
static mut BUFFER: [u8; SIZE] = [0; SIZE];

static POS: AtomicUsize = AtomicUsize::new(0);

fn buf() -> *mut u8 {
    addr_of_mut!(BUFFER) as *mut u8
}

/// Clear the trace buffer. Called by [`crate::init`].
pub fn init() {
    // Keep the resource table alive through the link.
    let _ = crate::rsc_table::version();
    debug_assert_eq!(buf() as u32, layout::TRACE_BUF_BASE, "trace buffer not at its linked address");
    critical_section::with(|_| {
        // Clear the buffer only once, so a second call (e.g. from
        // `embassy_k3::init` after an early `trace::init`) keeps the output.
        if INITIALIZED.swap(true, Ordering::Relaxed) {
            return;
        }
        // SAFETY: exclusive access inside the critical section.
        unsafe { write_volatile(buf(), 0) };
        POS.store(0, Ordering::Relaxed);
    });
}

static INITIALIZED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Append raw bytes.
pub fn write_bytes(bytes: &[u8]) {
    critical_section::with(|_| {
        let mut pos = POS.load(Ordering::Relaxed);
        for &b in bytes {
            if pos >= SIZE - 1 {
                pos = 0;
            }
            // SAFETY: `pos < SIZE - 1`; exclusive access inside the critical section.
            unsafe { write_volatile(buf().add(pos), b) };
            pos += 1;
        }
        // SAFETY: `pos <= SIZE - 1`.
        unsafe { write_volatile(buf().add(pos), 0) };
        POS.store(pos, Ordering::Relaxed);
    });
}

/// `core::fmt::Write` adapter for the trace buffer.
pub struct Writer;

impl fmt::Write for Writer {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        write_bytes(s.as_bytes());
        Ok(())
    }
}

/// Write formatted text to the trace buffer.
#[macro_export]
macro_rules! print {
    ($($arg:tt)*) => {{
        let _ = core::fmt::Write::write_fmt(&mut $crate::trace::Writer, format_args!($($arg)*));
    }};
}

/// Write a formatted line to the trace buffer.
#[macro_export]
macro_rules! println {
    () => { $crate::trace::write_bytes(b"\n") };
    ($($arg:tt)*) => {{
        $crate::print!($($arg)*);
        $crate::trace::write_bytes(b"\n");
    }};
}
