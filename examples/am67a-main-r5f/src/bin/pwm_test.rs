//! EPWM test on header pins 29 / 31 / 33 (motor outputs 1-3) at 400 Hz.
//! Without a scope, the duty cycle is measured by sampling the pad level
//! through GPIO (the pad input buffer stays enabled).
#![no_std]
#![no_main]

use embassy_k3::gpio::Input;
use embassy_k3::println;
use embassy_k3::pwm::{Channel, Pwm};
use gemstone_o1::motors;

fn measure(pin: &Input<'_>) -> f32 {
    let mut high = 0u32;
    let n = 200_000u32;
    for _ in 0..n {
        if pin.is_high() {
            high += 1;
        }
    }
    high as f32 / n as f32
}

#[aarch32_rt::entry]
fn main() -> ! {
    let p = embassy_k3::init(Default::default());
    let mut pwm0 = match Pwm::new(p.EPWM0, 400) {
        Ok(p) => p,
        Err(e) => panic!("EPWM0: {e:?}"),
    };
    let mut pwm1 = match Pwm::new(p.EPWM1, 400) {
        Ok(p) => p,
        Err(e) => panic!("EPWM1: {e:?}"),
    };
    println!("pwm: tbclk {} Hz, period {} counts", pwm0.tbclk(), pwm0.period_counts());
    motors::configure_pins(3);
    // Pads of outputs 1-3 (GPIO1_15, GPIO1_17, GPIO1_18), read back through GPIO.
    let pads = [Input::new(p.GPIO1_15), Input::new(p.GPIO1_17), Input::new(p.GPIO1_18)];

    for (pulse_a, pulse_b) in [(1000u32, 2000u32), (1500, 1250), (2000, 1000)] {
        pwm0.set_pulse_us(Channel::A, pulse_a);
        pwm1.set_pulse_us(Channel::A, pulse_b);
        pwm1.set_pulse_us(Channel::B, pulse_a);
        // Let the shadow registers load.
        let t = embassy_k3::gtc::now() + 200 * 10_000;
        while embassy_k3::gtc::now() < t {}
        let period_us = 1_000_000.0 / 400.0;
        let m = pads.each_ref().map(measure);
        println!(
            "set {pulse_a}/{pulse_b}/{pulse_a} us -> measured {:.0}/{:.0}/{:.0} us (cnt {} {})",
            m[0] * period_us,
            m[1] * period_us,
            m[2] * period_us,
            pwm0.counter(),
            pwm1.counter()
        );
    }
    // Leave outputs low.
    pwm0.set_duty_counts(Channel::A, 0);
    pwm1.set_duty_counts(Channel::A, 0);
    pwm1.set_duty_counts(Channel::B, 0);
    println!("pwm test done");
    loop {
        embassy_k3::remoteproc::poll();
    }
}
