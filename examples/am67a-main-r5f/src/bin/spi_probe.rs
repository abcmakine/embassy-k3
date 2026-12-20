// SPDX-License-Identifier: Apache-2.0
//! Probe the sensor chip selects of MCU_MCSPI0 at several clock rates,
//! before and after configuring the ICM-20948.
#![no_std]
#![no_main]

use embassy_k3::println;
use embassy_k3::spi::{DeviceConfig, Spi};
use embedded_hal::spi::{Operation, MODE_0};

fn probe(spi: &Spi, tag: &str) {
    for hz in [1_000_000u32, 4_000_000, 6_250_000, 7_142_857, 8_333_333, 10_000_000, 12_500_000] {
        let cfg = DeviceConfig { frequency: hz, mode: MODE_0 };
        let mut ok = [0u32; 2];
        for _ in 0..100 {
            for (i, (cs, reg, want)) in [(1u8, 0x0Fu8, 0xB4u8), (3, 0x00, 0xEA)].iter().enumerate() {
                let mut r = [0u8];
                let _ = spi.transaction(*cs, &cfg, &mut [Operation::Write(&[reg | 0x80]), Operation::Read(&mut r)]);
                if r[0] == *want {
                    ok[i] += 1;
                }
            }
        }
        println!("{tag} {hz:>8} Hz: baro {:>3}/100 imu {:>3}/100", ok[0], ok[1]);
    }
}

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::trace::init();
    let spi = Spi::new(gemstone_o1::SENSOR_SPI, gemstone_o1::SENSOR_SPI_CONFIG).unwrap();
    probe(&spi, "reset");

    // Same ICM-20948 writes as the driver does (1 MHz).
    let slow = DeviceConfig { frequency: 1_000_000, mode: MODE_0 };
    let wr = |reg: u8, v: u8| {
        let _ = spi.transaction(3, &slow, &mut [Operation::Write(&[reg, v])]);
    };
    let spin_ms = |ms: u64| {
        let until = embassy_k3::gtc::now() + ms * 200_000;
        while embassy_k3::gtc::now() < until {
            embassy_k3::remoteproc::poll();
        }
    };
    wr(0x06, 0x80);
    spin_ms(100);
    wr(0x06, 0x01);
    spin_ms(20);
    wr(0x03, 0x10);
    probe(&spi, "icm-cfg");
    println!("done");
    loop {
        embassy_k3::remoteproc::poll();
    }
}
