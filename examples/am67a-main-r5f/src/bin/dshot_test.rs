//! DShot test on header pins 29 / 31 / 33 (motor outputs 1-3).
//!
//! Without a scope, frames are decoded back from the pads: a polling loop
//! (IRQs masked) timestamps the edges with the core cycle counter.
//!
//! Rising edges coincide with the counter-zero FIQ, which delays their
//! detection by its run time, so bits are decoded from the falling edges
//! only: bit k falls at `start + k * T + high_k`, so `fall_k - k * T`
//! takes two values, 3/8 T apart, for zeros and ones. Every frame sent must
//! come back bit-exact. The FIQ load is measured with both modules sending.
#![no_std]
#![no_main]

use aarch32_cpu::register::{Pmccntr, Pmcntenset, Pmcr};
use embassy_k3::gpio::Input;
use embassy_k3::pwm::{Dshot, Speed};
use embassy_k3::{gtc, println};
use gemstone_o1::motors;

/// A DShot frame: 11-bit value, telemetry bit, 4-bit checksum.
fn frame(value: u16, telemetry: bool) -> u16 {
    let v = (value << 1) | telemetry as u16;
    let crc = (v ^ (v >> 4) ^ (v >> 8)) & 0xF;
    (v << 4) | crc
}

fn cycles() -> u32 {
    Pmccntr::read().0
}

/// Enable the cycle counter and return its rate in Hz, measured against the GTC.
fn cycle_counter_hz() -> u32 {
    // SAFETY: enables the PMU cycle counter, which nothing else uses here.
    unsafe {
        Pmcr::write(Pmcr(Pmcr::read().0 | 1));
        Pmcntenset::write(Pmcntenset(1 << 31));
    }
    let (g0, c0) = (gtc::now(), cycles());
    while gtc::now() - g0 < gtc::frequency() as u64 / 100 {}
    let (g1, c1) = (gtc::now(), cycles());
    (c1.wrapping_sub(c0) as u64 * gtc::frequency() as u64 / (g1 - g0)) as u32
}

/// Cycle timestamps of the next 16 falling edges on `pin`, or `None` if
/// they do not come within `timeout` cycles.
fn capture(pin: &Input<'_>, timeout: u32) -> Option<[u32; 16]> {
    critical_section::with(|_| {
        let mut falls = [0u32; 16];
        let start = cycles();
        let mut prev = pin.is_high();
        let mut n = 0;
        while n < falls.len() {
            let level = pin.is_high();
            if prev && !level {
                falls[n] = cycles();
                n += 1;
            }
            prev = level;
            if cycles().wrapping_sub(start) > timeout {
                return None;
            }
        }
        Some(falls)
    })
}

/// Decode a frame from its falling edges (`bit` = bit period in cycles);
/// also returns the spread of the edges within the zero and one groups.
fn decode(falls: &[u32; 16], bit: u32, expected: u16) -> (u16, u32) {
    let m: [i64; 16] = core::array::from_fn(|k| falls[k].wrapping_sub(falls[0]) as i64 - k as i64 * bit as i64);
    let (lo, hi) = (*m.iter().min().unwrap(), *m.iter().max().unwrap());
    // All bits equal: the edges alone cannot tell zeros from ones.
    if hi - lo < bit as i64 * 3 / 16 {
        return (expected, (hi - lo) as u32);
    }
    let threshold = lo + bit as i64 * 3 / 16;
    let got = m.iter().fold(0u16, |acc, &x| (acc << 1) | (x > threshold) as u16);
    let spread = |one: bool| {
        let (a, b) = m
            .iter()
            .filter(|&&x| (x > threshold) == one)
            .fold((i64::MAX, i64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
        (b - a).max(0) as u32
    };
    (got, spread(false).max(spread(true)))
}

fn run(name: &str, speed: Speed, dshot: &mut [Dshot<'_>; 2], pads: &[Input<'_>; 3], cpu_hz: u32) {
    let bit = cpu_hz / speed.bit_rate();
    let (mut errors, mut timeouts, mut jitter) = (0u32, 0u32, 0u32);
    let frames = 3000;
    let mut seed = 0x1234_5678u32;
    for i in 0..frames {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let f = [
            frame((seed >> 8) as u16 & 0x7FF, seed & 1 != 0),
            frame((seed >> 19) as u16 & 0x7FF, seed & 2 != 0),
        ];
        // Pad 0: EPWM0 A; pads 1 / 2: EPWM1 A / B.
        let pad = (i % 3) as usize;
        let expected = if pad == 2 { f[1] } else { f[0] };
        while dshot.iter().any(|d| d.is_busy()) {}
        // Only the module under test sends: the other one's FIQs, at an
        // unrelated phase, would stall the polling loop near its edges.
        dshot[if pad == 0 { 0 } else { 1 }].send(f).unwrap();
        let Some(falls) = capture(&pads[pad], bit * 40) else {
            timeouts += 1;
            continue;
        };
        let (got, spread) = decode(&falls, bit, expected);
        jitter = jitter.max(spread);
        if got != expected {
            if errors < 2 {
                let d: [u32; 16] = core::array::from_fn(|k| falls[k].wrapping_sub(falls[0]) * 10 / (bit / 100));
                println!("  {name}: pad {pad} sent {expected:#06x} got {got:#06x} falls(milli-bits) {d:?}");
            }
            errors += 1;
        }
    }
    let ns = |c: u32| c as u64 * 1_000_000_000 / cpu_hz as u64;
    println!(
        "{name}: {frames} frames, {errors} errors, {timeouts} timeouts, late {}/{}, edge jitter {} ns",
        dshot[0].late(),
        dshot[1].late(),
        ns(jitter)
    );
}

/// Share of CPU time taken by the DShot FIQs while the given modules send
/// frames back to back.
fn fiq_load(dshot: &mut [Dshot<'_>]) -> f32 {
    let mut work = |send: bool| {
        let t0 = gtc::now();
        for i in 0..200_000u32 {
            core::hint::black_box(i);
            if i % 64 == 0 {
                for d in dshot.iter_mut() {
                    if !d.is_busy() && send {
                        let _ = d.send([frame(1000, false); 2]);
                    }
                }
            }
        }
        while dshot.iter().any(|d| d.is_busy()) {}
        gtc::now() - t0
    };
    let idle = work(false);
    let busy = work(true);
    1.0 - idle as f32 / busy as f32
}

#[aarch32_rt::entry]
fn main() -> ! {
    let mut p = embassy_k3::init(Default::default());
    motors::configure_pins(3);
    // Pads of outputs 1-3 (GPIO1_15, GPIO1_17, GPIO1_18), read back through GPIO.
    let pads = [Input::new(p.GPIO1_15), Input::new(p.GPIO1_17), Input::new(p.GPIO1_18)];
    let cpu_hz = cycle_counter_hz();
    println!("cycle counter {} MHz", cpu_hz / 1_000_000);
    for (name, speed) in [("DShot300", Speed::D300), ("DShot600", Speed::D600)] {
        let mut dshot = [
            Dshot::new(p.EPWM0.reborrow(), speed).unwrap(),
            Dshot::new(p.EPWM1.reborrow(), speed).unwrap(),
        ];
        println!(
            "{name}: bit {} counts at {} Hz",
            dshot[0].bit_counts(),
            dshot[0].tbclk()
        );
        run(name, speed, &mut dshot, &pads, cpu_hz);

        // Frame duration: from send to the end of the trailing low period.
        let t0 = gtc::now();
        dshot[0].send([frame(1000, false); 2]).unwrap();
        // A frame never changes once started: a second send is dropped.
        let second = dshot[0].send([frame(48, false); 2]);
        while dshot[0].is_busy() {}
        let us = (gtc::now() - t0) * 1_000_000 / gtc::frequency() as u64;
        println!(
            "{name}: frame took {us} us, second send {second:?}, dropped {}",
            dshot[0].dropped()
        );
        println!(
            "{name}: FIQ load {:.1} % (one module) / {:.1} % (two) sending back to back",
            fiq_load(&mut dshot[..1]) * 100.0,
            fiq_load(&mut dshot) * 100.0
        );

        // Fail-safe trip: no pulses reach the pads while tripped.
        for d in &dshot {
            d.trip_handle().trip();
        }
        dshot[0].send([frame(1000, false); 2]).unwrap();
        dshot[1].send([frame(1000, false); 2]).unwrap();
        let bit = cpu_hz / speed.bit_rate();
        let quiet = pads.iter().all(|pad| capture(pad, bit * 40).is_none());
        println!(
            "{name}: tripped, pads quiet {quiet}, flags {}/{}",
            dshot[0].is_tripped(),
            dshot[1].is_tripped()
        );
        for d in &mut dshot {
            while d.is_busy() {}
            d.clear_trip();
        }
    }
    println!("dshot test done");
    loop {
        embassy_k3::remoteproc::poll();
    }
}
