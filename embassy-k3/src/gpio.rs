//! GPIO (TI DaVinci-style GPIO modules GPIO0, GPIO1, MCU_GPIO0).
//!
//! Every line is a peripheral singleton (`p.GPIO1_15`), so a line can only be
//! driven by one driver at a time. The pad must be muxed to GPIO (mux mode 7)
//! for output; see [`crate::pinmux`]. Reading the level works whatever the
//! pad mux, as long as the pad's input buffer is enabled.
//!
//! Linux drives GPIO lines of the same modules. The data registers are
//! write-1 set/clear, but the direction register is shared: it is changed with
//! a read-modify-write that can race with Linux. Use lines Linux does not own.
//!
//! Edge interrupts go through the SoC interrupt routers and are not supported yet.
//!
//! Register offsets: TI MCU+ SDK `source/drivers/gpio/v0/cslr_gpio.h`.

use core::convert::Infallible;
use core::ptr::{read_volatile, write_volatile};

use embassy_hal_internal::{Peri, PeripheralType, impl_peripheral};

/// GPIO module.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Port {
    Gpio0 = 0,
    Gpio1 = 1,
    McuGpio0 = 2,
}

impl Port {
    const fn base(self) -> usize {
        match self {
            Port::Gpio0 => 0x0060_0000,
            Port::Gpio1 => 0x0060_1000,
            Port::McuGpio0 => 0x0420_1000,
        }
    }
}

const fn dir(bank: usize) -> usize {
    0x10 + bank * 0x28
}
const fn out_data(bank: usize) -> usize {
    0x14 + bank * 0x28
}
const fn set_data(bank: usize) -> usize {
    0x18 + bank * 0x28
}
const fn clr_data(bank: usize) -> usize {
    0x1C + bank * 0x28
}
const fn in_data(bank: usize) -> usize {
    0x20 + bank * 0x28
}

/// Logic level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Low,
    High,
}

impl From<bool> for Level {
    fn from(v: bool) -> Self {
        if v { Level::High } else { Level::Low }
    }
}

impl From<Level> for bool {
    fn from(l: Level) -> bool {
        l == Level::High
    }
}

pub(crate) trait SealedPin {
    fn pin_port(&self) -> u8;

    #[inline]
    fn _port(&self) -> Port {
        match self.pin_port() >> 7 {
            0 => Port::Gpio0,
            1 => Port::Gpio1,
            _ => Port::McuGpio0,
        }
    }

    #[inline]
    fn _line(&self) -> u8 {
        self.pin_port() & 0x7F
    }
}

/// A GPIO line.
#[allow(private_bounds)]
pub trait Pin: PeripheralType + Into<AnyPin> + SealedPin + Sized + 'static {
    /// The GPIO module of this line.
    #[inline]
    fn port(&self) -> Port {
        self._port()
    }

    /// The line number inside its module (e.g. 15 for `GPIO1_15`).
    #[inline]
    fn line(&self) -> u8 {
        self._line()
    }
}

/// Any GPIO line, type-erased.
pub struct AnyPin {
    pin_port: u8,
}

impl AnyPin {
    /// Steal a line by port and number.
    ///
    /// # Safety
    ///
    /// The line must not be in use by another driver.
    pub unsafe fn steal(port: Port, line: u8) -> Peri<'static, Self> {
        // SAFETY: the caller guarantees exclusive use.
        unsafe {
            Peri::new_unchecked(Self {
                pin_port: ((port as u8) << 7) | line,
            })
        }
    }
}

impl_peripheral!(AnyPin);

impl SealedPin for AnyPin {
    #[inline]
    fn pin_port(&self) -> u8 {
        self.pin_port
    }
}

impl Pin for AnyPin {}

macro_rules! impl_pins {
    ($($name:ident => ($port:ident, $line:literal),)*) => {
        $(
            impl SealedPin for crate::peripherals::$name {
                #[inline]
                fn pin_port(&self) -> u8 {
                    ((Port::$port as u8) << 7) | $line
                }
            }
            impl Pin for crate::peripherals::$name {}
            impl From<crate::peripherals::$name> for AnyPin {
                fn from(_: crate::peripherals::$name) -> Self {
                    Self { pin_port: ((Port::$port as u8) << 7) | $line }
                }
            }
        )*
    };
}

include!(concat!(env!("OUT_DIR"), "/pins.rs"));

#[derive(Clone, Copy)]
struct Regs {
    base: usize,
    bank: usize,
    bit: u32,
}

impl Regs {
    fn of(pin: &impl Pin) -> Self {
        let line = pin.line() as usize;
        Self {
            base: pin.port().base(),
            bank: line / 32,
            bit: 1 << (line % 32),
        }
    }

    #[inline]
    fn read(&self, off: usize) -> u32 {
        // SAFETY: GPIO MMIO read.
        unsafe { read_volatile((self.base + off) as *const u32) }
    }

    #[inline]
    fn write(&self, off: usize, v: u32) {
        // SAFETY: GPIO MMIO write.
        unsafe { write_volatile((self.base + off) as *mut u32, v) }
    }

    fn set_dir_input(&self, input: bool) {
        critical_section::with(|_| {
            let d = self.read(dir(self.bank));
            self.write(dir(self.bank), if input { d | self.bit } else { d & !self.bit });
        });
    }
}

/// A GPIO line that can switch between input and output.
pub struct Flex<'d> {
    _pin: Peri<'d, AnyPin>,
    regs: Regs,
}

impl<'d> Flex<'d> {
    /// Wrap a line without changing its direction.
    pub fn new(pin: Peri<'d, impl Pin>) -> Self {
        let pin: Peri<'d, AnyPin> = pin.into();
        let regs = Regs::of(&*pin);
        Self { _pin: pin, regs }
    }

    /// Make the line an input.
    pub fn set_as_input(&mut self) {
        self.regs.set_dir_input(true);
    }

    /// Make the line an output (the output level is set first by the caller).
    pub fn set_as_output(&mut self) {
        self.regs.set_dir_input(false);
    }

    /// Pad level.
    #[inline]
    pub fn is_high(&self) -> bool {
        self.regs.read(in_data(self.regs.bank)) & self.regs.bit != 0
    }

    /// Pad level.
    #[inline]
    pub fn is_low(&self) -> bool {
        !self.is_high()
    }

    /// Pad level.
    #[inline]
    pub fn get_level(&self) -> Level {
        self.is_high().into()
    }

    /// Drive high (takes effect while the line is an output).
    #[inline]
    pub fn set_high(&mut self) {
        self.regs.write(set_data(self.regs.bank), self.regs.bit);
    }

    /// Drive low (takes effect while the line is an output).
    #[inline]
    pub fn set_low(&mut self) {
        self.regs.write(clr_data(self.regs.bank), self.regs.bit);
    }

    /// Drive `level`.
    #[inline]
    pub fn set_level(&mut self, level: Level) {
        match level {
            Level::High => self.set_high(),
            Level::Low => self.set_low(),
        }
    }

    /// Level the output register drives.
    #[inline]
    pub fn is_set_high(&self) -> bool {
        self.regs.read(out_data(self.regs.bank)) & self.regs.bit != 0
    }

    /// Invert the driven level.
    #[inline]
    pub fn toggle(&mut self) {
        if self.is_set_high() {
            self.set_low()
        } else {
            self.set_high()
        }
    }
}

/// A GPIO input.
pub struct Input<'d> {
    pin: Flex<'d>,
}

impl<'d> Input<'d> {
    /// Make `pin` an input. Pulls are a pad setting, see [`crate::pinmux`].
    pub fn new(pin: Peri<'d, impl Pin>) -> Self {
        let mut pin = Flex::new(pin);
        pin.set_as_input();
        Self { pin }
    }

    #[inline]
    pub fn is_high(&self) -> bool {
        self.pin.is_high()
    }

    #[inline]
    pub fn is_low(&self) -> bool {
        self.pin.is_low()
    }

    #[inline]
    pub fn get_level(&self) -> Level {
        self.pin.get_level()
    }
}

/// A GPIO output.
pub struct Output<'d> {
    pin: Flex<'d>,
}

impl<'d> Output<'d> {
    /// Make `pin` an output driving `initial`.
    pub fn new(pin: Peri<'d, impl Pin>, initial: Level) -> Self {
        let mut pin = Flex::new(pin);
        pin.set_level(initial);
        pin.set_as_output();
        Self { pin }
    }

    #[inline]
    pub fn set_high(&mut self) {
        self.pin.set_high()
    }

    #[inline]
    pub fn set_low(&mut self) {
        self.pin.set_low()
    }

    #[inline]
    pub fn set_level(&mut self, level: Level) {
        self.pin.set_level(level)
    }

    #[inline]
    pub fn is_set_high(&self) -> bool {
        self.pin.is_set_high()
    }

    #[inline]
    pub fn toggle(&mut self) {
        self.pin.toggle()
    }
}

impl embedded_hal::digital::ErrorType for Flex<'_> {
    type Error = Infallible;
}

impl embedded_hal::digital::InputPin for Flex<'_> {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(Flex::is_high(self))
    }
    fn is_low(&mut self) -> Result<bool, Infallible> {
        Ok(Flex::is_low(self))
    }
}

impl embedded_hal::digital::OutputPin for Flex<'_> {
    fn set_high(&mut self) -> Result<(), Infallible> {
        Flex::set_high(self);
        Ok(())
    }
    fn set_low(&mut self) -> Result<(), Infallible> {
        Flex::set_low(self);
        Ok(())
    }
}

impl embedded_hal::digital::StatefulOutputPin for Flex<'_> {
    fn is_set_high(&mut self) -> Result<bool, Infallible> {
        Ok(Flex::is_set_high(self))
    }
    fn is_set_low(&mut self) -> Result<bool, Infallible> {
        Ok(!Flex::is_set_high(self))
    }
}

impl embedded_hal::digital::ErrorType for Input<'_> {
    type Error = Infallible;
}

impl embedded_hal::digital::InputPin for Input<'_> {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(Input::is_high(self))
    }
    fn is_low(&mut self) -> Result<bool, Infallible> {
        Ok(Input::is_low(self))
    }
}

impl embedded_hal::digital::ErrorType for Output<'_> {
    type Error = Infallible;
}

impl embedded_hal::digital::OutputPin for Output<'_> {
    fn set_high(&mut self) -> Result<(), Infallible> {
        Output::set_high(self);
        Ok(())
    }
    fn set_low(&mut self) -> Result<(), Infallible> {
        Output::set_low(self);
        Ok(())
    }
}

impl embedded_hal::digital::StatefulOutputPin for Output<'_> {
    fn is_set_high(&mut self) -> Result<bool, Infallible> {
        Ok(Output::is_set_high(self))
    }
    fn is_set_low(&mut self) -> Result<bool, Infallible> {
        Ok(!Output::is_set_high(self))
    }
}
