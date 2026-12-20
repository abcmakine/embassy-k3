// SPDX-License-Identifier: Apache-2.0
//! Panic handler that writes the panic message to the trace buffer.

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    aarch32_cpu::interrupt::disable();
    crate::println!("\n*** PANIC: {info}");
    // Keep answering the mailbox so Linux can still stop the core.
    loop {
        crate::remoteproc::poll();
    }
}
