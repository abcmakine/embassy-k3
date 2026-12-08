//! Probe the on-board sensors on MCU_MCSPI0 with the blocking and the async
//! SPI driver, and compare results and timing.
//!
//! - WHO_AM_I of both chip selects at several clocks (blocking and async)
//! - a 40-byte read (crosses the 32-byte async FIFO chunk) must match
//! - time of a 14-byte IMU burst, blocking vs async
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_k3::executor::Executor;
use embassy_k3::println;
use embassy_k3::spi::{Async, DeviceConfig, Spi};
use embassy_time::Instant;
use embedded_hal::spi::{MODE_0, Operation};
use static_cell::StaticCell;

const CLOCKS: [u32; 5] = [1_000_000, 4_000_000, 7_142_857, 10_000_000, 12_500_000];
const IDS: [(u8, u8, u8); 2] = [(1, 0x0F, 0xB4), (3, 0x00, 0xEA)];

fn cfg(hz: u32) -> DeviceConfig {
    DeviceConfig {
        frequency: hz,
        mode: MODE_0,
    }
}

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
    gemstone_o1::configure_sensor_pins();
    let mut blocking_regs = [0u8; 40];
    let blocking_us;

    // Blocking driver.
    {
        let mut spi = Spi::new_blocking(p.MCU_MCSPI0.reborrow(), gemstone_o1::sensor_spi_config()).unwrap();
        for hz in CLOCKS {
            let mut ok = [0u32; 2];
            for _ in 0..100 {
                for (i, (cs, reg, want)) in IDS.iter().enumerate() {
                    let mut r = [0u8];
                    let _ = spi.blocking_transaction(
                        *cs,
                        &cfg(hz),
                        &mut [Operation::Write(&[reg | 0x80]), Operation::Read(&mut r)],
                    );
                    ok[i] += (r[0] == *want) as u32;
                }
            }
            println!("blocking {hz:>8} Hz: baro {:>3}/100 imu {:>3}/100", ok[0], ok[1]);
        }
        let _ = spi.blocking_transaction(
            3,
            &cfg(7_000_000),
            &mut [Operation::Write(&[0x80]), Operation::Read(&mut blocking_regs)],
        );
        let mut b = [0u8; 14];
        let t0 = Instant::now();
        for _ in 0..100 {
            let _ = spi.blocking_transaction(
                3,
                &cfg(7_000_000),
                &mut [Operation::Write(&[0x2D | 0x80]), Operation::Read(&mut b)],
            );
        }
        blocking_us = t0.elapsed().as_micros() as f32 / 100.0;
    }

    // Async driver on the same controller.
    let mut spi: Spi<'_, Async> = Spi::new(p.MCU_MCSPI0.reborrow(), gemstone_o1::sensor_spi_config()).unwrap();
    for hz in CLOCKS {
        let mut ok = [0u32; 2];
        for _ in 0..100 {
            for (i, (cs, reg, want)) in IDS.iter().enumerate() {
                let mut r = [0u8];
                let _ = spi
                    .transaction(
                        *cs,
                        &cfg(hz),
                        &mut [Operation::Write(&[reg | 0x80]), Operation::Read(&mut r)],
                    )
                    .await;
                ok[i] += (r[0] == *want) as u32;
            }
        }
        println!("async    {hz:>8} Hz: baro {:>3}/100 imu {:>3}/100", ok[0], ok[1]);
    }
    let mut async_regs = [0u8; 40];
    let r = spi
        .transaction(
            3,
            &cfg(7_000_000),
            &mut [Operation::Write(&[0x80]), Operation::Read(&mut async_regs)],
        )
        .await;
    println!(
        "40-byte read: {r:?}, match={} (first bytes {:02x?})",
        // INT_STATUS* (0x19..=0x1C) clear on read.
        (0..40).all(|i| (0x19..=0x1C).contains(&i) || async_regs[i] == blocking_regs[i]),
        &async_regs[..4]
    );

    let mut b = [0u8; 14];
    let t0 = Instant::now();
    for _ in 0..100 {
        let _ = spi
            .transaction(
                3,
                &cfg(7_000_000),
                &mut [Operation::Write(&[0x2D | 0x80]), Operation::Read(&mut b)],
            )
            .await;
    }
    let async_us = t0.elapsed().as_micros() as f32 / 100.0;
    println!("14-byte IMU read @7 MHz: blocking {blocking_us:.1} us, async {async_us:.1} us");
    println!("done");
}
