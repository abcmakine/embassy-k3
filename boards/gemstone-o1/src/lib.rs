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
//! Data lines: D0 = MOSI, D1 = MISO (`ti,pindir-d0-out-d1-in`).
//!
//! The R5F must own MCU_MCSPI0 exclusively: Linux's `omap2_mcspi` driver
//! shares the controller's interrupt and clears `IRQENABLE` from its handler,
//! which loses the R5F's end-of-transfer interrupts. Install the
//! `gemstone-o1-r5f` device tree overlay (`tools/install-r5f-overlay.sh`) so
//! Linux leaves the controller alone, and call [`configure_sensor_pins`]
//! since Linux then no longer muxes the pads.
#![no_std]

pub mod icm20948;
pub mod lps22df;

use embassy_k3::spi::{self, DeviceConfig, PinDir};
use embedded_hal::spi::MODE_0;

/// SPI controller of the on-board sensors (`p.MCU_MCSPI0`).
pub type SensorSpi = embassy_k3::peripherals::MCU_MCSPI0;

/// Controller configuration for [`SensorSpi`].
pub fn sensor_spi_config() -> spi::Config {
    let mut c = spi::Config::default();
    c.pin_dir = PinDir::D0OutD1In;
    c
}

/// Mux the sensor SPI pads (CLK, D0, D1, CS1, CS3) and the IMU enable pad,
/// with the values of the board device tree's `mcu-spi0-default-pins`.
pub fn configure_sensor_pins() {
    use embassy_k3::pinmux::{PIN_INPUT, PIN_OUTPUT, set_mcu};
    for &(pad, mux, cfg) in &[
        (0x04, 0, PIN_OUTPUT), // MCU_SPI0_CS1
        (0x34, 2, PIN_OUTPUT), // MCU_SPI0_CS3
        (0x08, 0, PIN_OUTPUT), // MCU_SPI0_CLK
        (0x0C, 0, PIN_OUTPUT), // MCU_SPI0_D0 (MOSI)
        (0x10, 0, PIN_INPUT),  // MCU_SPI0_D1 (MISO)
        (0x30, 7, PIN_OUTPUT), // MCU_GPIO0_12 (IMU enable, held by Linux)
    ] {
        set_mcu(pad, mux, cfg);
    }
}

/// I2C on the 40-pin header (pins 3 / 5): MCU_I2C0 (`p.MCU_I2C0`), e.g. for
/// an external compass. Linux binds it too (vendor overlay `i2c1-400000`);
/// reserve it for the R5F before use.
pub type HeaderI2c = embassy_k3::peripherals::MCU_I2C0;

/// RC receiver UART on the 40-pin header: UART1 (`p.UART1`), the
/// Raspberry Pi serial pins.
///
/// | Signal | Header pin | Pad | Mux |
/// |---|---|---|---|
/// | TX (to receiver RX) | 8  | 0x1B0 | 2 |
/// | RX (from receiver TX) | 10 | 0x1AC | 2 |
///
/// Linux binds UART1 (`/dev/ttyS3`) unless the `gemstone-o1-r5f` overlay
/// reserves it for the R5F. No other header pin reaches a free UART:
/// UART6 (pins 7 / 11) is the Bluetooth UART, WKUP_UART0 (pins 18 / 26)
/// belongs to the wake-up domain, and UART2-5 / MCU_UART0 have no header
/// ball (AM67A datasheet SPRSPA3B, tables 5-74 to 5-79).
///
/// Source: Linux pinmux `main-uart1-default-pins`.
pub type RcUart = embassy_k3::peripherals::UART1;

/// Mux header pins 8 / 10 to UART1 TX / RX (see [`RcUart`]).
pub fn configure_rc_uart_pins() {
    use embassy_k3::pinmux::{PIN_INPUT_PULLUP, PIN_OUTPUT, set_main};
    set_main(0x1B0, 2, PIN_OUTPUT); // UART1_TXD
    // Pull-up: the line idles high, so an unplugged receiver reads as idle.
    set_main(0x1AC, 2, PIN_INPUT_PULLUP); // UART1_RXD
}

/// Chip select of the LPS22DF barometer.
pub const BARO_CS: u8 = 1;
/// SPI settings of the LPS22DF barometer.
pub const BARO_SPI: DeviceConfig = DeviceConfig {
    frequency: 8_000_000,
    mode: MODE_0,
};

/// Chip select of the ICM-20948 IMU.
pub const IMU_CS: u8 = 3;
/// SPI settings of the ICM-20948 for sensor reads (datasheet maximum 7 MHz).
pub const IMU_SPI: DeviceConfig = DeviceConfig {
    frequency: 7_000_000,
    mode: MODE_0,
};
/// Conservative SPI clock used while configuring the ICM-20948.
pub const IMU_SPI_SLOW: DeviceConfig = DeviceConfig {
    frequency: 1_000_000,
    mode: MODE_0,
};

/// Motor / servo outputs on the 40-pin header (EPWM).
///
/// | Output | Header pin | Signal | Pad | Mux | GPIO (readback) |
/// |---|---|---|---|---|---|
/// | 1 | 29 | EHRPWM0_A | 0x1B4 | 2 | GPIO1_15 |
/// | 2 | 31 | EHRPWM1_A | 0x1BC | 2 | GPIO1_17 |
/// | 3 | 33 | EHRPWM1_B | 0x1C0 | 2 | GPIO1_18 |
/// | 4 | 32 | EHRPWM0_B | 0x1B8 | 2 | GPIO1_16 |
///
/// All four are EPWM outputs, so DShot and the fail-safe [`Trip`] cover
/// them alike. EHRPWM0_B also reaches header pin 8 (pad 0x1B0, mux 6), but
/// that pin is the RC receiver's UART1 TX ([`RcUart`]). Pin 32 is ECAP0 in
/// the vendor overlay `pwm-ecap0-gpio12`, which the R5F overlay installer
/// drops.
///
/// Source: vendor PWM overlays (`k3-am67a-t3-gem-o1-pwm-*.dtso`), the
/// Gemstone pinmux DT (`k3-am67a-t3-gem-o1-pinmux.dtsi`); output 4 verified
/// on pin 32 by reading the pad back through GPIO.
///
/// [`Trip`]: embassy_k3::pwm::Trip
pub mod motors {
    use embassy_k3::gpio::Port;
    use embassy_k3::pinmux;
    use embassy_k3::pwm::Channel;

    /// One motor output.
    #[derive(Clone, Copy, Debug)]
    pub struct Output {
        /// EPWM module index (EPWM0 / EPWM1).
        pub epwm: u8,
        pub channel: Channel,
        /// MAIN pad offset (`J722S_IOPAD`).
        pub pad: u32,
        /// Pad mux mode selecting the EPWM signal.
        pub mux: u8,
        /// GPIO line of the pad, to read the level back.
        pub gpio: (Port, u8),
    }

    /// The motor outputs in order.
    pub const OUTPUTS: [Output; 4] = [
        Output {
            epwm: 0,
            channel: Channel::A,
            pad: 0x1B4,
            mux: 2,
            gpio: (Port::Gpio1, 15),
        },
        Output {
            epwm: 1,
            channel: Channel::A,
            pad: 0x1BC,
            mux: 2,
            gpio: (Port::Gpio1, 17),
        },
        Output {
            epwm: 1,
            channel: Channel::B,
            pad: 0x1C0,
            mux: 2,
            gpio: (Port::Gpio1, 18),
        },
        Output {
            epwm: 0,
            channel: Channel::B,
            pad: 0x1B8,
            mux: 2,
            gpio: (Port::Gpio1, 16),
        },
    ];

    /// Mux the first `n` outputs (1..=4) to EPWM. The input buffer stays on
    /// so the level can be read back through GPIO.
    pub fn configure_pins(n: usize) {
        for o in OUTPUTS.iter().take(n.min(4)) {
            pinmux::set_main(o.pad, o.mux, pinmux::PIN_OUTPUT | pinmux::INPUT_EN);
        }
    }
}
