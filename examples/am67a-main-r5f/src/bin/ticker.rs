//! Embassy executor + embassy-time on the AM67A MAIN R5F.
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_k3::executor::Executor;
use embassy_k3::println;
use embassy_time::{Duration, Instant, Ticker, Timer};
use static_cell::StaticCell;

#[embassy_executor::task]
async fn fast() {
    let mut ticker = Ticker::every(Duration::from_millis(250));
    let mut n: u32 = 0;
    loop {
        ticker.next().await;
        n = n.wrapping_add(1);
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
async fn main_task(spawner: Spawner) {
    embassy_k3::init(Default::default());
    println!(
        "embassy-k3: executor up, timer rev {:#x}",
        embassy_k3::dmtimer::DmTimer::new(embassy_k3::dmtimer::Instance::Timer2).revision()
    );

    spawner.spawn(fast().unwrap());

    let start = Instant::now();
    loop {
        Timer::after_secs(1).await;
        println!("tick {} ms", start.elapsed().as_millis());
    }
}
