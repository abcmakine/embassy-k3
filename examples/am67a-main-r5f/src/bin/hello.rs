// SPDX-License-Identifier: Apache-2.0
//! Minimal bring-up: no executor, no interrupts. Prints to the trace buffer.
#![no_std]
#![no_main]

use embassy_k3::{gtc, println};

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::trace::init();
    println!("embassy-k3: hello from the AM67A MAIN R5F");
    println!("GTC enabled={} cntfid0={} Hz", gtc::is_enabled(), gtc::frequency());

    let mut n: u32 = 0;
    let mut next = gtc::now();
    loop {
        next += embassy_k3::chip::GTC_HZ; // 1 s
        while gtc::now() < next {
            // No interrupts here: poll the mailbox so Linux can stop the core.
            embassy_k3::remoteproc::poll();
        }
        n += 1;
        println!("alive {n}");
    }
}
