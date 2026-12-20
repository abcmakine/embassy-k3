// SPDX-License-Identifier: Apache-2.0
//! CPU benchmark: integer + float work timed with the GTC.
//! Used to compare cache configurations.
#![no_std]
#![no_main]

use core::hint::black_box;

use embassy_k3::{gtc, println};

#[inline(never)]
fn int_work(n: u32) -> u32 {
    let mut x = 0x1234_5678u32;
    for i in 0..n {
        x = x.rotate_left(5) ^ i.wrapping_mul(2_654_435_761);
    }
    x
}

#[inline(never)]
fn float_work(n: u32) -> f32 {
    // A small complementary-filter style update, like an attitude loop.
    let mut a = 0.0f32;
    let mut v = 0.0f32;
    for i in 0..n {
        let g = black_box(i as f32 * 1.0e-3);
        v = 0.98 * (v + g * 0.001) + 0.02 * libm_sqrt(g + 1.0);
        a += v * 0.5;
    }
    a
}

fn libm_sqrt(x: f32) -> f32 {
    // VFP has a hardware square root.
    let r: f32;
    unsafe { core::arch::asm!("vsqrt.f32 {0}, {1}", out(sreg) r, in(sreg) x) };
    r
}

static mut BUF: [u32; 16 * 1024] = [0; 16 * 1024];

#[inline(never)]
fn mem_work() -> u32 {
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(BUF) };
    for (i, b) in buf.iter_mut().enumerate() {
        *b = i as u32;
    }
    buf.iter().fold(0u32, |a, &b| a.wrapping_add(b))
}

fn time<T>(name: &str, f: impl FnOnce() -> T) {
    let t0 = gtc::now();
    let r = black_box(f());
    let us = (gtc::now() - t0) / 200;
    let _ = r;
    println!("{name:>6}: {us:>8} us");
}

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::trace::init();
    println!("bench: caches {}", if embassy_k3::cache::enabled() { "on" } else { "off" });
    time("int", || int_work(1_000_000));
    time("float", || float_work(200_000));
    time("mem", mem_work);
    println!("done");
    loop {
        embassy_k3::remoteproc::poll();
    }
}
