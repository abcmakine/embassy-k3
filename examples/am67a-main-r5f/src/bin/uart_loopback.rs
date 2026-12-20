// SPDX-License-Identifier: Apache-2.0
//! UART6 in internal loopback: async RX via interrupt + ring buffer.
//! No wiring needed (the UART pins are not used in loopback mode).
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_k3::executor::Executor;
use embassy_k3::println;
use embassy_k3::uart::{Config, Instance, Uart};
use embassy_time::{with_timeout, Duration, Instant};
use static_cell::StaticCell;

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::init(Default::default());
    static EXECUTOR: StaticCell<Executor> = StaticCell::new();
    EXECUTOR.init(Executor::new()).run(|spawner| spawner.spawn(main_task(spawner).unwrap()))
}

#[embassy_executor::task]
async fn main_task(_spawner: Spawner) {
    for baud in [115_200u32, 420_000, 921_600, 3_000_000] {
        let mut uart = match Uart::new(Instance::Uart6, Config { baudrate: baud, loopback: true }) {
            Ok(u) => u,
            Err(e) => {
                println!("uart @{baud}: {e:?}");
                continue;
            }
        };
        let msg: [u8; 200] = core::array::from_fn(|i| (i * 7 + baud as usize) as u8);
        let t0 = Instant::now();
        uart.blocking_write(&msg);
        let mut got = [0u8; 200];
        let mut n = 0;
        while n < got.len() {
            match with_timeout(Duration::from_millis(100), uart.read(&mut got[n..])).await {
                Ok(k) => n += k,
                Err(_) => break,
            }
        }
        let us = t0.elapsed().as_micros();
        println!(
            "uart6 @{baud}: {n}/200 bytes, match={} in {us} us (expect ~{} us), overruns={} framing={}",
            got[..n] == msg[..n],
            200 * 10 * 1_000_000 / baud as u64,
            uart.overruns(),
            uart.framing_errors()
        );
        drop(uart);
        embassy_k3::uart::release(Instance::Uart6);
    }
    println!("uart test done");
}
