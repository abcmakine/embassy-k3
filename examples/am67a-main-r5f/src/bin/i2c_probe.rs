//! I2C test on I2C0 against the on-board TI HDC2010 humidity / temperature
//! sensor (address 0x41): fixed ID registers, a multi-byte write-read, a
//! measurement, and a NACK from an unused address. Polling only, so Linux's
//! (idle) driver on this bus does not see interrupts.
//!
//! Side effect: once the R5F has requested I2C0 through TISCI, Linux cannot
//! read the HDC2010 until the next boot (`Could not read sensor measurement`).
#![no_std]
#![no_main]

use embassy_k3::i2c::{self, I2c};
use embassy_k3::{gtc, println};
use embedded_hal::i2c::I2c as _;

const HDC2010: u8 = 0x41;

fn delay_ms(ms: u64) {
    let t = gtc::now() + ms * 200_000;
    while gtc::now() < t {}
}

#[aarch32_rt::entry]
fn main() -> ! {
    let mut p = embassy_k3::init(Default::default());
    for freq in [100_000u32, 400_000] {
        let mut cfg = i2c::Config::default();
        cfg.frequency = freq;
        let mut bus = match I2c::new_blocking(p.I2C0.reborrow(), cfg) {
            Ok(b) => b,
            Err(e) => panic!("I2C0: {e:?}"),
        };
        // Manufacturer ID (0xFC..0xFD, LSB first) and device ID (0xFE..0xFF) in one read.
        let mut id = [0u8; 4];
        let r = bus.write_read(HDC2010, &[0xFC], &mut id);
        let manuf = u16::from_le_bytes([id[0], id[1]]);
        let dev = u16::from_le_bytes([id[2], id[3]]);
        println!("{freq} Hz: ids {r:?} manuf {manuf:#06x} (0x5449) device {dev:#06x} (0x07d0)");

        // Single-shot measurement: MEASUREMENT_CONFIG (0x0F) bit 0.
        let r1 = bus.write(HDC2010, &[0x0F, 0x01]);
        delay_ms(5);
        let mut raw = [0u8; 4];
        let r2 = bus.write_read(HDC2010, &[0x00], &mut raw);
        let t = u16::from_le_bytes([raw[0], raw[1]]) as f32 * 165.0 / 65536.0 - 40.0;
        let h = u16::from_le_bytes([raw[2], raw[3]]) as f32 * 100.0 / 65536.0;
        println!("  measure {r1:?}/{r2:?}: T {t:.1} C, RH {h:.1} %");

        // An address nobody answers.
        let r3 = bus.write(0x55, &[0]);
        let r4 = bus.read(0x55, &mut [0u8; 1]);
        let r5 = bus.write(0x55, &[]);
        println!("  0x55: write {r3:?}, read {r4:?}, probe {r5:?}");
        // The bus still works after the NACKs.
        let mut again = [0u8; 2];
        let r6 = bus.write_read(HDC2010, &[0xFE], &mut again);
        println!("  after NACK: {r6:?} device {:#06x}", u16::from_le_bytes(again));
    }
    println!("i2c test done");
    loop {
        embassy_k3::remoteproc::poll();
    }
}
