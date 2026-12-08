//! Minimal TDK ICM-20948 driver (accelerometer, gyroscope, temperature) over SPI.
//!
//! Register map: ICM-20948 datasheet DS-000189. Registers are banked; bank 0
//! holds the sensor outputs, bank 2 the full-scale and rate settings.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::{Operation, SpiDevice};

const REG_BANK_SEL: u8 = 0x7F;

// Bank 0
const WHO_AM_I: u8 = 0x00;
const USER_CTRL: u8 = 0x03;
const PWR_MGMT_1: u8 = 0x06;
const PWR_MGMT_2: u8 = 0x07;
const ACCEL_XOUT_H: u8 = 0x2D;

// Bank 2
const GYRO_SMPLRT_DIV: u8 = 0x00;
const GYRO_CONFIG_1: u8 = 0x01;
const ACCEL_SMPLRT_DIV_2: u8 = 0x11;
const ACCEL_CONFIG: u8 = 0x14;

/// Expected `WHO_AM_I` value.
pub const DEVICE_ID: u8 = 0xEA;

/// Gyroscope full scale.
#[derive(Clone, Copy, Debug)]
#[repr(u8)]
pub enum GyroRange {
    Dps250 = 0,
    Dps500 = 1,
    Dps1000 = 2,
    Dps2000 = 3,
}

impl GyroRange {
    /// LSB per degree/second.
    pub fn sensitivity(self) -> f32 {
        131.0 / (1 << self as u8) as f32
    }
}

/// Accelerometer full scale.
#[derive(Clone, Copy, Debug)]
#[repr(u8)]
pub enum AccelRange {
    G2 = 0,
    G4 = 1,
    G8 = 2,
    G16 = 3,
}

impl AccelRange {
    /// LSB per g.
    pub fn sensitivity(self) -> f32 {
        16384.0 / (1 << self as u8) as f32
    }
}

/// One raw sample.
#[derive(Clone, Copy, Debug, Default)]
pub struct Raw {
    pub accel: [i16; 3],
    pub gyro: [i16; 3],
    pub temp: i16,
}

/// One scaled sample.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sample {
    /// m/s^2
    pub accel: [f32; 3],
    /// rad/s
    pub gyro: [f32; 3],
    /// degrees Celsius
    pub temp: f32,
}

/// Driver errors.
#[derive(Debug)]
pub enum Error<E> {
    Spi(E),
    /// `WHO_AM_I` did not match.
    WrongId(u8),
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Error::Spi(e)
    }
}

/// ICM-20948 on an SPI device.
pub struct Icm20948<S> {
    spi: S,
    bank: u8,
    accel_range: AccelRange,
    gyro_range: GyroRange,
}

impl<S: SpiDevice> Icm20948<S> {
    /// Reset and configure the sensor.
    ///
    /// `gyro_rate_div`: output rate = 1125 Hz / (1 + div) with the DLPF on.
    pub async fn new(
        spi: S,
        delay: &mut impl DelayNs,
        accel_range: AccelRange,
        gyro_range: GyroRange,
        rate_div: u8,
    ) -> Result<Self, Error<S::Error>> {
        let mut dev = Self {
            spi,
            bank: 0xFF,
            accel_range,
            gyro_range,
        };
        dev.write(0, PWR_MGMT_1, 0x80).await?; // device reset
        delay.delay_ms(100).await;
        dev.bank = 0xFF;
        let id = dev.read_reg(0, WHO_AM_I).await?;
        if id != DEVICE_ID {
            return Err(Error::WrongId(id));
        }
        dev.write(0, PWR_MGMT_1, 0x01).await?; // wake, auto-select best clock
        delay.delay_ms(20).await;
        dev.write(0, USER_CTRL, 0x10).await?; // I2C_IF_DIS: SPI only
        dev.write(0, PWR_MGMT_2, 0x00).await?; // all axes on

        // Gyro: DLPF on (FCHOICE = 1), DLPFCFG = 1 (~197 Hz), range.
        dev.write(2, GYRO_CONFIG_1, (1 << 3) | ((gyro_range as u8) << 1) | 1)
            .await?;
        dev.write(2, GYRO_SMPLRT_DIV, rate_div).await?;
        // Accel: DLPF on, DLPFCFG = 1 (~246 Hz), range.
        dev.write(2, ACCEL_CONFIG, (1 << 3) | ((accel_range as u8) << 1) | 1)
            .await?;
        dev.write(2, ACCEL_SMPLRT_DIV_2, rate_div).await?;
        dev.select_bank(0).await?;
        delay.delay_ms(20).await;
        Ok(dev)
    }

    async fn select_bank(&mut self, bank: u8) -> Result<(), S::Error> {
        if self.bank != bank {
            self.spi.write(&[REG_BANK_SEL, bank << 4]).await?;
            self.bank = bank;
        }
        Ok(())
    }

    async fn write(&mut self, bank: u8, reg: u8, value: u8) -> Result<(), S::Error> {
        self.select_bank(bank).await?;
        self.spi.write(&[reg & 0x7F, value]).await
    }

    async fn read_reg(&mut self, bank: u8, reg: u8) -> Result<u8, S::Error> {
        self.select_bank(bank).await?;
        let mut buf = [0u8];
        self.spi
            .transaction(&mut [Operation::Write(&[reg | 0x80]), Operation::Read(&mut buf)])
            .await?;
        Ok(buf[0])
    }

    /// Read accelerometer, gyroscope and temperature in one burst.
    pub async fn read_raw(&mut self) -> Result<Raw, S::Error> {
        self.select_bank(0).await?;
        let mut b = [0u8; 14];
        self.spi
            .transaction(&mut [Operation::Write(&[ACCEL_XOUT_H | 0x80]), Operation::Read(&mut b)])
            .await?;
        let w = |i: usize| i16::from_be_bytes([b[i], b[i + 1]]);
        Ok(Raw {
            accel: [w(0), w(2), w(4)],
            gyro: [w(6), w(8), w(10)],
            temp: w(12),
        })
    }

    /// Read and scale one sample.
    pub async fn read(&mut self) -> Result<Sample, S::Error> {
        let r = self.read_raw().await?;
        let a = 9.80665 / self.accel_range.sensitivity();
        let g = core::f32::consts::PI / 180.0 / self.gyro_range.sensitivity();
        Ok(Sample {
            accel: r.accel.map(|v| v as f32 * a),
            gyro: r.gyro.map(|v| v as f32 * g),
            temp: r.temp as f32 / 333.87 + 21.0,
        })
    }

    /// The SPI device, e.g. to raise its clock after configuration.
    pub fn spi_mut(&mut self) -> &mut S {
        &mut self.spi
    }

    /// Release the SPI device.
    pub fn release(self) -> S {
        self.spi
    }
}

impl<S: SpiDevice> Icm20948<S> {
    /// `WHO_AM_I` of the device.
    pub async fn who_am_i(&mut self) -> Result<u8, S::Error> {
        self.read_reg(0, WHO_AM_I).await
    }
}
