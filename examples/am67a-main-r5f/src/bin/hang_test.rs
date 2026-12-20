// SPDX-License-Identifier: Apache-2.0
//! Safety test: hang forever with IRQs disabled. Linux must still be able to
//! stop the core, because the mailbox is served from FIQ.
#![no_std]
#![no_main]

use embassy_k3::println;

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::init(Default::default());
    println!("hang_test: spinning with IRQs disabled; `r5f-run --stop` must still work");
    critical_section::with(|_| loop {
        core::hint::spin_loop();
    })
}
