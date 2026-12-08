//! UART3 (unused by Linux) in internal loopback: async TX (THR interrupt) and async RX
//! (interrupt + ring buffer). No wiring needed: the pins are not used in
//! loopback mode.
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_k3::executor::Executor;
use embassy_k3::println;
use embassy_k3::uart::{Config, Uart};
use embassy_time::{Duration, Instant, with_timeout};
use static_cell::StaticCell;

#[aarch32_rt::entry]
fn main() -> ! {
    static EXECUTOR: StaticCell<Executor> = StaticCell::new();
    EXECUTOR
        .init(Executor::new())
        .run(|spawner| spawner.spawn(main_task(spawner).unwrap()))
}

#[embassy_executor::task]
async fn main_task(_spawner: Spawner) {
    let mut p = embassy_k3::init(Default::default());
    for baud in [115_200u32, 420_000, 921_600, 3_000_000] {
        let mut config = Config::default();
        config.baudrate = baud;
        config.loopback = true;
        let mut uart = match Uart::new(p.UART3.reborrow(), config) {
            Ok(u) => u,
            Err(e) => {
                println!("uart @{baud}: {e:?}");
                continue;
            }
        };
        let msg: [u8; 200] = core::array::from_fn(|i| (i * 7 + baud as usize) as u8);
        let mut got = [0u8; 200];
        let t0 = Instant::now();
        // RX is collected by the interrupt into the 512-byte ring buffer
        // while the async write refills the TX FIFO, so nothing is lost.
        uart.write(&msg).await;
        let mut n = 0;
        while n < got.len() {
            match with_timeout(Duration::from_millis(100), uart.read(&mut got[n..])).await {
                Ok(k) => n += k,
                Err(_) => break,
            }
        }
        let us = t0.elapsed().as_micros();
        println!(
            "uart3 @{baud}: {n}/200 bytes, match={} in {us} us (expect ~{} us), overruns={} framing={}",
            got[..n] == msg[..n],
            200 * 10 * 1_000_000 / baud as u64,
            uart.overruns(),
            uart.framing_errors()
        );
    }
    println!("uart test done");
}
