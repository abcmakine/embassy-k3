//! UART3 (unused by Linux) in internal loopback: async TX (THR interrupt) and async RX
//! (interrupt + ring buffer). No wiring needed: the pins are not used in
//! loopback mode.
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_k3::executor::Executor;
use embassy_k3::println;
use embassy_k3::uart::{Config, Parity, StopBits, Uart};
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
    // The last case is the SBUS frame format (100 kbaud, 8E2).
    for (baud, parity, stop_bits) in [
        (115_200u32, Parity::None, StopBits::One),
        (420_000, Parity::None, StopBits::One),
        (921_600, Parity::None, StopBits::One),
        (3_000_000, Parity::None, StopBits::One),
        (100_000, Parity::Even, StopBits::Two),
    ] {
        let mut config = Config::default();
        config.baudrate = baud;
        config.parity = parity;
        config.stop_bits = stop_bits;
        config.loopback = true;
        let bits = 10 + (parity != Parity::None) as u64 + (stop_bits == StopBits::Two) as u64;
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
            "uart3 @{baud} {bits} bits/char: {n}/200 bytes, match={} in {us} us (expect ~{} us), overruns={} framing={} parity={}",
            got[..n] == msg[..n],
            200 * bits * 1_000_000 / baud as u64,
            uart.overruns(),
            uart.framing_errors(),
            uart.parity_errors()
        );
    }
    println!("uart test done");
}
