// SPDX-License-Identifier: Apache-2.0
//! Find which step of the `sensors` start-up makes the LPS22DF stop answering:
//! read its WHO_AM_I after every step.
#![no_std]
#![no_main]

use embassy_k3::println;
use embassy_k3::spi::{DeviceConfig, Spi};
use embedded_hal::spi::{Operation, MODE_0};

const SLOW: DeviceConfig = DeviceConfig { frequency: 1_000_000, mode: MODE_0 };

fn baro(spi: &Spi, step: &str) {
    let mut ok = 0;
    let mut last = 0u8;
    for _ in 0..20 {
        let mut r = [0u8];
        let _ = spi.transaction(1, &SLOW, &mut [Operation::Write(&[0x8F]), Operation::Read(&mut r)]);
        last = r[0];
        if r[0] == 0xB4 {
            ok += 1;
        }
    }
    println!("{step:<28} baro {ok:>2}/20 (last {last:#04x})");
}

fn spin_ms(ms: u64) {
    let until = embassy_k3::gtc::now() + ms * 200_000;
    while embassy_k3::gtc::now() < until {
        embassy_k3::remoteproc::poll();
    }
}

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::trace::init();
    let spi = Spi::new(gemstone_o1::SENSOR_SPI, gemstone_o1::SENSOR_SPI_CONFIG).unwrap();
    baro(&spi, "spi new");
    embassy_k3::init(Default::default());
    baro(&spi, "embassy_k3::init");

    let wr = |reg: u8, v: u8| {
        let _ = spi.transaction(3, &SLOW, &mut [Operation::Write(&[reg, v])]);
    };
    let steps: &[(&str, u8, u8, u64)] = &[
        ("icm reset", 0x06, 0x80, 100),
        ("icm wake", 0x06, 0x01, 20),
        ("icm USER_CTRL i2c off", 0x03, 0x10, 0),
        ("icm PWR_MGMT_2", 0x07, 0x00, 0),
        ("icm bank 2", 0x7F, 0x20, 0),
        ("icm GYRO_CONFIG_1", 0x01, 0x0F, 0),
        ("icm GYRO_SMPLRT_DIV", 0x00, 0x00, 0),
        ("icm ACCEL_CONFIG", 0x14, 0x0B, 0),
        ("icm ACCEL_SMPLRT_DIV_2", 0x11, 0x00, 0),
        ("icm bank 0", 0x7F, 0x00, 20),
    ];
    for &(name, reg, v, ms) in steps {
        wr(reg, v);
        spin_ms(ms);
        baro(&spi, name);
    }
    // A 14-byte IMU burst at 7 MHz, as the 1 kHz loop does.
    let fast = DeviceConfig { frequency: 7_000_000, mode: MODE_0 };
    let mut b = [0u8; 14];
    let _ = spi.transaction(3, &fast, &mut [Operation::Write(&[0x2D | 0x80]), Operation::Read(&mut b)]);
    baro(&spi, "icm burst @7MHz");
    spin_ms(500);
    baro(&spi, "after 500 ms");
    println!("done");
    loop {
        embassy_k3::remoteproc::poll();
    }
}
