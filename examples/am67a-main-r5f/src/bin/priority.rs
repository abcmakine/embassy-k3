//! Priority test: a 1 kHz "control loop" in a high-priority interrupt executor
//! keeps its timing while the thread executor runs a CPU hog that only yields
//! every ~5 ms.
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_k3::executor::{Executor, InterruptExecutor, SOFT_IRQ};
use embassy_k3::{gtc, println};
use embassy_time::{Duration, Instant, Ticker, Timer};
use static_cell::StaticCell;

static HIGH: InterruptExecutor = InterruptExecutor::new();
fn high_irq() {
    // SAFETY: only called from HIGH's own software interrupt.
    unsafe { HIGH.on_interrupt() }
}

#[embassy_executor::task]
async fn control_loop() {
    let period = Duration::from_hz(1000);
    let mut ticker = Ticker::every(period);
    let mut next = Instant::now() + period;
    let (mut n, mut max_late, mut sum_late) = (0u32, 0u64, 0u64);
    loop {
        ticker.next().await;
        let late = Instant::now().saturating_duration_since(next).as_ticks();
        next += period;
        max_late = max_late.max(late);
        sum_late += late;
        n += 1;
        if n == 2000 {
            // GTC ticks are 5 ns.
            println!(
                "high   1kHz: late avg {} ns, max {} ns",
                sum_late * 5 / n as u64,
                max_late * 5
            );
            n = 0;
            max_late = 0;
            sum_late = 0;
        }
    }
}

#[embassy_executor::task]
async fn cpu_hog() {
    let mut x = 1u32;
    loop {
        // ~5 ms of work without yielding.
        let until = gtc::now() + 5 * 200_000;
        while gtc::now() < until {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        }
        core::hint::black_box(x);
        Timer::after_micros(100).await;
    }
}

#[embassy_executor::task]
async fn thread_loop() {
    // The same loop in the thread executor, for comparison (suffers from the hog).
    let period = Duration::from_hz(1000);
    let mut ticker = Ticker::every(period);
    let mut next = Instant::now() + period;
    let (mut n, mut max_late) = (0u32, 0u64);
    loop {
        ticker.next().await;
        let late = Instant::now().saturating_duration_since(next).as_ticks();
        next += period;
        max_late = max_late.max(late);
        n += 1;
        if n == 400 {
            println!("thread 1kHz: late max {} us", max_late * 5 / 1000);
            n = 0;
            max_late = 0;
        }
    }
}

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::init(Default::default());
    println!("priority test: high = InterruptExecutor on VIM {} prio 2", SOFT_IRQ[0]);

    let high = HIGH.start(SOFT_IRQ[0], 2, high_irq);
    high.spawn(control_loop().unwrap());

    static EXECUTOR: StaticCell<Executor> = StaticCell::new();
    EXECUTOR.init(Executor::new()).run(|spawner: Spawner| {
        spawner.spawn(cpu_hog().unwrap());
        spawner.spawn(thread_loop().unwrap());
    })
}
