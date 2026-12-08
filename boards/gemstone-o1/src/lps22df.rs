//! Minimal ST LPS22DF barometer driver over SPI.
//!
//! Register map: LPS22DF datasheet DS13998.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::{Operation, SpiDevice};

const IF_CTRL: u8 = 0x0E;
const WHO_AM_I: u8 = 0x0F;
const CTRL_REG1: u8 = 0x10;
const CTRL_REG2: u8 = 0x11;
const PRESS_OUT_XL: u8 = 0x28;

/// Expected `WHO_AM_I` value.
pub const DEVICE_ID: u8 = 0xB4;

/// Output data rate.
#[derive(Clone, Copy, Debug)]
#[repr(u8)]
pub enum Odr {
    Hz1 = 1,
    Hz4 = 2,
    Hz10 = 3,
    Hz25 = 4,
    Hz50 = 5,
    Hz75 = 6,
    Hz100 = 7,
    Hz200 = 8,
}

/// One sample.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sample {
    /// Pascal
    pub pressure: f32,
    /// degrees Celsius
    pub temp: f32,
}

/// Driver errors.
#[derive(Debug)]
pub enum Error<E> {
    Spi(E),
    WrongId(u8),
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Error::Spi(e)
    }
}

/// LPS22DF on an SPI device.
pub struct Lps22df<S> {
    spi: S,
}

impl<S: SpiDevice> Lps22df<S> {
    /// Reset and start continuous measurement at `odr` (low-noise mode, block data update).
    pub async fn new(spi: S, delay: &mut impl DelayNs, odr: Odr) -> Result<Self, Error<S::Error>> {
        let mut dev = Self { spi };
        let id = dev.read_reg(WHO_AM_I).await?;
        if id != DEVICE_ID {
            return Err(Error::WrongId(id));
        }
        dev.write_reg(CTRL_REG2, 0x04).await?; // SWRESET
        delay.delay_ms(5).await;
        dev.write_reg(IF_CTRL, 0x40).await?; // I2C_I3C_DIS: SPI only
        dev.write_reg(CTRL_REG2, 0x08).await?; // BDU
        // ODR, AVG = 3 (32 samples) for low noise.
        dev.write_reg(CTRL_REG1, ((odr as u8) << 3) | 0x03).await?;
        Ok(dev)
    }

    async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), S::Error> {
        self.spi.write(&[reg & 0x7F, value]).await
    }

    async fn read_reg(&mut self, reg: u8) -> Result<u8, S::Error> {
        let mut b = [0u8];
        self.spi
            .transaction(&mut [Operation::Write(&[reg | 0x80]), Operation::Read(&mut b)])
            .await?;
        Ok(b[0])
    }

    /// Latest pressure and temperature.
    pub async fn read(&mut self) -> Result<Sample, S::Error> {
        let mut b = [0u8; 5];
        self.spi
            .transaction(&mut [Operation::Write(&[PRESS_OUT_XL | 0x80]), Operation::Read(&mut b)])
            .await?;
        // 24-bit two's complement, 4096 LSB/hPa.
        let p = ((b[2] as i32) << 24 | (b[1] as i32) << 16 | (b[0] as i32) << 8) >> 8;
        let t = i16::from_le_bytes([b[3], b[4]]);
        Ok(Sample {
            pressure: p as f32 / 4096.0 * 100.0,
            temp: t as f32 / 100.0,
        })
    }
}
