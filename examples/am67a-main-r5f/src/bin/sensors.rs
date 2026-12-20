// SPDX-License-Identifier: Apache-2.0
//! On-board sensors of the Gemstone O1 read by the MAIN R5F:
//! ICM-20948 IMU at 1 kHz and LPS22DF barometer at 25 Hz, on MCU_MCSPI0.
//!
//! Linux must not use `/dev/spidev0.*` while this runs.
#![no_std]
#![no_main]

use core::cell::RefCell;

use critical_section::Mutex;
use embassy_executor::Spawner;
use embassy_k3::executor::Executor;
use embassy_k3::println;
use embassy_k3::spi::{SharedSpi, Spi, SpiDevice};
use embassy_time::{Delay, Duration, Instant, Ticker};
use gemstone_o1::icm20948::{AccelRange, GyroRange, Icm20948};
use gemstone_o1::lps22df::{Lps22df, Odr};
use static_cell::StaticCell;

static SPI: StaticCell<SharedSpi> = StaticCell::new();

#[embassy_executor::task]
async fn imu_task(mut imu: Icm20948<SpiDevice<'static>>) {
    let period = Duration::from_hz(1000);
    let mut ticker = Ticker::every(period);
    let mut n = 0u32;
    let mut sum = [0f32; 6];
    let mut max_read_us = 0u64;
    let mut max_late_us = 0u64;
    let mut errors = 0u32;
    let mut next = Instant::now() + period;
    loop {
        ticker.next().await;
        let woke = Instant::now();
        max_late_us = max_late_us.max(woke.saturating_duration_since(next).as_micros());
        next += period;

        match imu.read() {
            Ok(s) => {
                for i in 0..3 {
                    sum[i] += s.accel[i];
                    sum[3 + i] += s.gyro[i];
                }
                n += 1;
                max_read_us = max_read_us.max(woke.elapsed().as_micros());
                if n == 1000 {
                    let m = sum.map(|v| v / n as f32);
                    let g = libm_sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
                    println!(
                        "imu  acc[m/s2]=({:6.2},{:6.2},{:6.2}) |a|={:5.2} gyro[dps]=({:6.2},{:6.2},{:6.2}) T={:4.1}C read<= {}us late<= {}us err={}",
                        m[0], m[1], m[2], g,
                        m[3].to_degrees(), m[4].to_degrees(), m[5].to_degrees(),
                        s.temp, max_read_us, max_late_us, errors
                    );
                    n = 0;
                    sum = [0.0; 6];
                    max_read_us = 0;
                    max_late_us = 0;
                }
            }
            Err(_) => errors += 1,
        }
    }
}

#[embassy_executor::task]
async fn baro_task(mut baro: Lps22df<SpiDevice<'static>>) {
    let mut ticker = Ticker::every(Duration::from_hz(25));
    let mut n = 0u32;
    let mut p0 = 0f32;
    loop {
        ticker.next().await;
        if let Ok(s) = baro.read() {
            if p0 == 0.0 && s.pressure > 10_000.0 {
                p0 = s.pressure;
            }
            n += 1;
            if n % 25 == 0 {
                // Barometric formula, relative to the first reading.
                let alt = 44330.0 * (1.0 - powf(s.pressure / p0, 0.190_295));
                println!("baro p={:9.1} Pa T={:5.2}C rel.alt={:6.2} m", s.pressure, s.temp, alt);
            }
        }
    }
}

fn libm_sqrt(x: f32) -> f32 {
    let r: f32;
    unsafe { core::arch::asm!("vsqrt.f32 {0}, {1}", out(sreg) r, in(sreg) x) };
    r
}

/// x^y for x near 1 (ln/exp series), enough for the barometric formula.
fn powf(x: f32, y: f32) -> f32 {
    let u = (x - 1.0) / (x + 1.0);
    let u2 = u * u;
    let ln = 2.0 * u * (1.0 + u2 / 3.0 + u2 * u2 / 5.0 + u2 * u2 * u2 / 7.0);
    let z = ln * y;
    1.0 + z + z * z / 2.0 + z * z * z / 6.0 + z * z * z * z / 24.0
}

#[aarch32_rt::entry]
fn main() -> ! {
    static EXECUTOR: StaticCell<Executor> = StaticCell::new();
    EXECUTOR.init(Executor::new()).run(|spawner| spawner.spawn(main_task(spawner).unwrap()))
}

#[embassy_executor::task]
async fn main_task(spawner: Spawner) {
    embassy_k3::init(Default::default());

    let spi = Spi::new(gemstone_o1::SENSOR_SPI, gemstone_o1::SENSOR_SPI_CONFIG).unwrap();
    println!("sensors: MCU_MCSPI0 fclk {} Hz", spi.fclk());
    let bus: &'static SharedSpi = SPI.init(Mutex::new(RefCell::new(spi)));

    let mut delay = Delay;
    let imu_dev = Spi::device(bus, gemstone_o1::IMU_CS, gemstone_o1::IMU_SPI_SLOW);
    let mut imu = match Icm20948::new(imu_dev, &mut delay, AccelRange::G8, GyroRange::Dps2000, 0) {
        Ok(imu) => imu,
        Err(e) => panic!("ICM-20948 init: {e:?}"),
    };
    imu.spi_mut().set_config(gemstone_o1::IMU_SPI);
    println!("ICM-20948 ok (WHO_AM_I {:#x})", imu.who_am_i().unwrap_or(0));

    let baro_dev = Spi::device(bus, gemstone_o1::BARO_CS, gemstone_o1::BARO_SPI);
    let baro = match Lps22df::new(baro_dev, &mut delay, Odr::Hz25) {
        Ok(b) => b,
        Err(e) => panic!("LPS22DF init: {e:?}"),
    };
    println!("LPS22DF ok");

    spawner.spawn(imu_task(imu).unwrap());
    spawner.spawn(baro_task(baro).unwrap());
}
