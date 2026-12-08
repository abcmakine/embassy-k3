//! Watchdog (RTI8, interrupt mode): serviced loop, missed services, and a
//! hang with IRQs disabled, during which the fail-safe FIQ must still run.
//! Run it twice in a row: the second start must reset the running watchdog.
#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_executor::Spawner;
use embassy_k3::executor::Executor;
use embassy_k3::watchdog::{self, Watchdog};
use embassy_k3::{gtc, println};
use embassy_time::Timer;
use static_cell::StaticCell;

static FAIL_SAFE: AtomicU32 = AtomicU32::new(0);

/// Would cut the motor outputs; here it only counts.
fn fail_safe() {
    FAIL_SAFE.fetch_add(1, Ordering::Relaxed);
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
    let p = embassy_k3::init(Default::default());
    let mut cfg = watchdog::Config::default();
    cfg.timeout_us = 20_000;
    let mut wdt = match Watchdog::new(p.WDT, cfg, fail_safe) {
        Ok(w) => w,
        Err(e) => panic!("watchdog: {e:?}"),
    };
    println!("watchdog: timeout {} us", wdt.timeout_us());
    wdt.unleash();

    // 1 s serviced every 5 ms: no expiry.
    for _ in 0..200 {
        Timer::after_millis(5).await;
        wdt.pet();
    }
    println!(
        "serviced 1 s: expirations {} fail-safe {}",
        wdt.expirations(),
        FAIL_SAFE.load(Ordering::Relaxed)
    );

    // 100 ms without service: one expiry (the watchdog stays expired).
    Timer::after_millis(100).await;
    wdt.pet();
    println!("unserviced 100 ms: expirations {}", wdt.expirations());

    // Hang 100 ms with IRQs off: the FIQ must still run (once).
    let before = FAIL_SAFE.load(Ordering::Relaxed);
    critical_section::with(|_| {
        let until = gtc::now() + 100 * 200_000;
        while gtc::now() < until {}
    });
    wdt.pet();
    println!(
        "hang 100 ms with IRQs off: fail-safe ran {} times",
        FAIL_SAFE.load(Ordering::Relaxed) - before
    );

    // Keep servicing so the core can be stopped and restarted cleanly.
    let mut n = 0u32;
    loop {
        Timer::after_millis(5).await;
        wdt.pet();
        n += 1;
        if n == 200 {
            println!("still serviced: expirations {}", wdt.expirations());
        }
    }
}
