// SPDX-License-Identifier: Apache-2.0
//! T3 Gemstone O1 board support for the MAIN R5F.
//!
//! On-board sensors on MCU_MCSPI0 (Linux `spi0`, `/dev/spidev0.N`), from the
//! board device tree:
//!
//! | CS | Device | Max SCLK |
//! |---|---|---|
//! | 1 | ST LPS22DF barometer (`pressure@1`) | 8 MHz |
//! | 3 | TDK ICM-20948 9-axis IMU (`imu@3`) | 7 MHz |
//!
//! Data lines: D0 = MOSI, D1 = MISO (`ti,pindir-d0-out-d1-in`). Pin muxing is
//! done by Linux from the device tree, so Linux must not open the spidev nodes
//! while the R5F owns the bus.
#![no_std]

pub mod icm20948;
pub mod lps22df;

use embassy_k3::spi::{self, DeviceConfig, Instance, PinDir};
use embedded_hal::spi::MODE_0;

/// SPI controller of the on-board sensors.
pub const SENSOR_SPI: Instance = Instance::McuMcspi0;
/// Controller configuration for [`SENSOR_SPI`].
pub const SENSOR_SPI_CONFIG: spi::Config = spi::Config { pin_dir: PinDir::D0OutD1In };

/// Chip select of the LPS22DF barometer.
pub const BARO_CS: u8 = 1;
/// SPI settings of the LPS22DF barometer.
pub const BARO_SPI: DeviceConfig = DeviceConfig { frequency: 8_000_000, mode: MODE_0 };

/// Chip select of the ICM-20948 IMU.
pub const IMU_CS: u8 = 3;
/// SPI settings of the ICM-20948 for sensor reads (datasheet maximum 7 MHz).
pub const IMU_SPI: DeviceConfig = DeviceConfig { frequency: 7_000_000, mode: MODE_0 };
/// Conservative SPI clock used while configuring the ICM-20948.
pub const IMU_SPI_SLOW: DeviceConfig = DeviceConfig { frequency: 1_000_000, mode: MODE_0 };

/// Motor / servo outputs on the 40-pin header (EPWM).
///
/// | Output | Header pin | Signal | Pad | Mux | GPIO (readback) |
/// |---|---|---|---|---|---|
/// | 1 | 29 | EHRPWM0_A | 0x1B4 | 2 | GPIO1_15 |
/// | 2 | 31 | EHRPWM1_A | 0x1BC | 2 | GPIO1_17 |
/// | 3 | 33 | EHRPWM1_B | 0x1C0 | 2 | GPIO1_18 |
/// | 4 | 8  | EHRPWM0_B | 0x1B0 | 6 | GPIO1_14 (shared with UART1 TX) |
///
/// Source: vendor PWM overlays (`k3-am67a-t3-gem-o1-pwm-epwm*.dtso`).
pub mod motors {
    use embassy_k3::gpio::{Pin, Port};
    use embassy_k3::pinmux;
    use embassy_k3::pwm::{Channel, Instance};

    /// (EPWM module, channel, pad offset, mux, readback GPIO) per output.
    pub const OUTPUTS: [(Instance, Channel, u32, u8, Pin); 4] = [
        (Instance::Epwm0, Channel::A, 0x1B4, 2, Pin::new(Port::Gpio1, 15)),
        (Instance::Epwm1, Channel::A, 0x1BC, 2, Pin::new(Port::Gpio1, 17)),
        (Instance::Epwm1, Channel::B, 0x1C0, 2, Pin::new(Port::Gpio1, 18)),
        (Instance::Epwm0, Channel::B, 0x1B0, 6, Pin::new(Port::Gpio1, 14)),
    ];

    /// Mux the first `n` outputs (1..=4) to EPWM. Output 4 takes header pin 8
    /// from UART1 TX (`/dev/ttyS3`). The input buffer stays on so the level
    /// can be read back through GPIO.
    pub fn configure_pins(n: usize) {
        for o in OUTPUTS.iter().take(n.min(4)) {
            pinmux::set_main(o.2, o.3, pinmux::PIN_OUTPUT | pinmux::INPUT_EN);
        }
    }
}
