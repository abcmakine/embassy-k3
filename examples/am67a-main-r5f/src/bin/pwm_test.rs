//! EPWM test on header pins 29 / 31 / 33 / 32 (motor outputs 1-4) at 400 Hz.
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
    let mut p = embassy_k3::init(Default::default());
    let mut pwm0 = match Pwm::new(p.EPWM0.reborrow(), 400) {
        Ok(p) => p,
        Err(e) => panic!("EPWM0: {e:?}"),
    };
    let mut pwm1 = match Pwm::new(p.EPWM1, 400) {
        Ok(p) => p,
        Err(e) => panic!("EPWM1: {e:?}"),
    };
    println!("pwm: tbclk {} Hz, period {} counts", pwm0.tbclk(), pwm0.period_counts());
    motors::configure_pins(4);
    // Pads of outputs 1-4, read back through GPIO.
    let pads = [
        Input::new(p.GPIO1_15),
        Input::new(p.GPIO1_17),
        Input::new(p.GPIO1_18),
        Input::new(p.GPIO1_16),
    ];

    for (pulse_a, pulse_b) in [(1000u32, 2000u32), (1500, 1250), (2000, 1000)] {
        pwm0.set_pulse_us(Channel::A, pulse_a);
        pwm1.set_pulse_us(Channel::A, pulse_b);
        pwm1.set_pulse_us(Channel::B, pulse_a);
        pwm0.set_pulse_us(Channel::B, pulse_b);
        // Let the shadow registers load.
        let t = embassy_k3::gtc::now() + 200 * 10_000;
        while embassy_k3::gtc::now() < t {}
        let period_us = 1_000_000.0 / 400.0;
        let m = pads.each_ref().map(measure);
        println!(
            "set {pulse_a}/{pulse_b}/{pulse_a}/{pulse_b} us -> measured {:.0}/{:.0}/{:.0}/{:.0} us (cnt {} {})",
            m[0] * period_us,
            m[1] * period_us,
            m[2] * period_us,
            m[3] * period_us,
            pwm0.counter(),
            pwm1.counter()
        );
    }
    // Emergency stop through a trip handle (what a fail-safe FIQ would do).
    pwm0.set_pulse_us(Channel::A, 1500);
    pwm1.set_pulse_us(Channel::A, 1500);
    pwm1.set_pulse_us(Channel::B, 1500);
    pwm0.set_pulse_us(Channel::B, 1500);
    let trips = [pwm0.trip_handle(), pwm1.trip_handle()];
    for t in &trips {
        t.trip();
    }
    let t = embassy_k3::gtc::now() + 200 * 10_000;
    while embassy_k3::gtc::now() < t {}
    let m = pads.each_ref().map(measure);
    println!(
        "tripped: high {:.3}/{:.3}/{:.3}/{:.3} (expect 0), flags {}/{}",
        m[0],
        m[1],
        m[2],
        m[3],
        pwm0.is_tripped(),
        pwm1.is_tripped()
    );
    pwm0.clear_trip();
    pwm1.clear_trip();
    let t = embassy_k3::gtc::now() + 200 * 10_000;
    while embassy_k3::gtc::now() < t {}
    let m = pads.each_ref().map(measure);
    println!(
        "cleared: {:.0}/{:.0}/{:.0}/{:.0} us (expect 1500), flags {}/{}",
        m[0] * 2500.0,
        m[1] * 2500.0,
        m[2] * 2500.0,
        m[3] * 2500.0,
        pwm0.is_tripped(),
        pwm1.is_tripped()
    );

    // OneShot125: 125..250 us pulses at 2 kHz (one per 500 us period).
    let mut os = match Pwm::new(p.EPWM0.reborrow(), 2000) {
        Ok(p) => p,
        Err(e) => panic!("EPWM0 @2 kHz: {e:?}"),
    };
    println!(
        "oneshot125: tbclk {} Hz, period {} counts",
        os.tbclk(),
        os.period_counts()
    );
    for us in [125u32, 187, 250] {
        os.set_pulse_us(Channel::A, us);
        let t = embassy_k3::gtc::now() + 200 * 10_000;
        while embassy_k3::gtc::now() < t {}
        println!("  set {us} us -> measured {:.1} us", measure(&pads[0]) * 500.0);
    }
    os.set_duty_counts(Channel::A, 0);

    // Leave outputs low.
    pwm1.set_duty_counts(Channel::A, 0);
    pwm1.set_duty_counts(Channel::B, 0);
    println!("pwm test done");
    loop {
        embassy_k3::remoteproc::poll();
    }
}
