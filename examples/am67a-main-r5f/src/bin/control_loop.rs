//! Hard real-time loop: a 1 kHz `PeriodicTimer` interrupt (priority 0) reads
//! the ICM-20948 over blocking SPI from interrupt context, the way a flight
//! controller step would. The thread executor prints statistics.
//!
//! After a few seconds the handler deliberately runs too long five times to
//! check overrun counting.
#![no_std]
#![no_main]

use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use embassy_executor::Spawner;
use embassy_k3::executor::Executor;
use embassy_k3::spi::{Blocking, Spi};
use embassy_k3::timer::{self, PeriodicTimer};
use embassy_k3::{gtc, println};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::Timer;
use embedded_hal::spi::Operation;
use static_cell::StaticCell;

static SPI: Mutex<CriticalSectionRawMutex, RefCell<Option<Spi<'static, Blocking>>>> = Mutex::new(RefCell::new(None));

static RUNS: AtomicU32 = AtomicU32::new(0);
static ERRORS: AtomicU32 = AtomicU32::new(0);
static LAST_START: AtomicU64 = AtomicU64::new(0);
/// Largest deviation of the start-to-start interval from 1 ms, in GTC ticks.
static MAX_JITTER: AtomicU64 = AtomicU64::new(0);
/// Longest handler run time, in GTC ticks.
static MAX_RUN: AtomicU64 = AtomicU64::new(0);
static LAST_AZ: AtomicU32 = AtomicU32::new(0);
/// Remaining handler calls that overrun on purpose.
static FORCE_OVERRUN: AtomicU32 = AtomicU32::new(0);

const PERIOD_TICKS: u64 = 200_000; // 1 ms of GTC

fn control_step() {
    let start = gtc::now();
    let last = LAST_START.swap(start, Ordering::Relaxed);
    if last != 0 {
        let dev = (start - last).abs_diff(PERIOD_TICKS);
        MAX_JITTER.fetch_max(dev, Ordering::Relaxed);
    }

    // ACCEL_XOUT_H .. GYRO_ZOUT_L (bank 0, 0x2D..0x3A).
    let mut raw = [0u8; 12];
    let ok = SPI.lock(|s| {
        s.borrow_mut().as_mut().map(|spi| {
            spi.blocking_transaction(
                gemstone_o1::IMU_CS,
                &gemstone_o1::IMU_SPI,
                &mut [Operation::Write(&[0x2D | 0x80]), Operation::Read(&mut raw)],
            )
        })
    });
    match ok {
        Some(Ok(())) => LAST_AZ.store(i16::from_be_bytes([raw[4], raw[5]]) as u32, Ordering::Relaxed),
        _ => {
            ERRORS.fetch_add(1, Ordering::Relaxed);
        }
    }

    if FORCE_OVERRUN.load(Ordering::Relaxed) > 0 {
        FORCE_OVERRUN.fetch_sub(1, Ordering::Relaxed);
        let until = gtc::now() + PERIOD_TICKS * 6 / 5; // 1.2 ms
        while gtc::now() < until {}
    }

    RUNS.fetch_add(1, Ordering::Relaxed);
    MAX_RUN.fetch_max(gtc::now() - start, Ordering::Relaxed);
}

fn imu_write(spi: &mut Spi<'static, Blocking>, reg: u8, val: u8) {
    let _ = spi.blocking_transaction(
        gemstone_o1::IMU_CS,
        &gemstone_o1::IMU_SPI_SLOW,
        &mut [Operation::Write(&[reg, val])],
    );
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
    gemstone_o1::configure_sensor_pins();

    let mut spi = Spi::new_blocking(p.MCU_MCSPI0, gemstone_o1::sensor_spi_config()).unwrap();
    let mut who = [0u8];
    let _ = spi.blocking_transaction(
        gemstone_o1::IMU_CS,
        &gemstone_o1::IMU_SPI_SLOW,
        &mut [Operation::Write(&[0x80]), Operation::Read(&mut who)],
    );
    imu_write(&mut spi, 0x7F, 0x00); // REG_BANK_SEL = 0
    imu_write(&mut spi, 0x06, 0x01); // PWR_MGMT_1: wake, auto clock
    Timer::after_millis(30).await;
    println!("control_loop: WHO_AM_I {:#x}", who[0]);
    SPI.lock(|s| s.borrow_mut().replace(spi));

    let mut cfg = timer::Config::default();
    cfg.frequency = 1000;
    cfg.priority = 0;
    let tick = PeriodicTimer::new(p.TIMER3, cfg, control_step).unwrap();
    println!("control_loop: TIMER3 period {} ns, priority 0", tick.period_ns());

    for sec in 1..=6u32 {
        Timer::after_secs(1).await;
        if sec == 4 {
            FORCE_OVERRUN.store(5, Ordering::Relaxed);
        }
        println!(
            "t={sec}s runs {} err {} jitter<= {} ns run<= {} ns overruns {} az_raw {}",
            RUNS.swap(0, Ordering::Relaxed),
            ERRORS.load(Ordering::Relaxed),
            MAX_JITTER.swap(0, Ordering::Relaxed) * 5,
            MAX_RUN.swap(0, Ordering::Relaxed) * 5,
            tick.overruns(),
            LAST_AZ.load(Ordering::Relaxed) as i16,
        );
    }
    drop(tick);
    println!("control_loop done");
}
