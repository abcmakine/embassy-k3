//! Dump the MCU pad configuration, MCU_GPIO0 and MCU_MCSPI0 registers
//! (debug aid for the on-board sensor bus).
#![no_std]
#![no_main]

use embassy_k3::println;

fn rd(a: usize) -> u32 {
    // SAFETY: MMIO read of an always-present register.
    unsafe { core::ptr::read_volatile(a as *const u32) }
}

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::trace::init();
    println!("MCU pads:");
    for off in (0x00..=0x3C).step_by(4) {
        println!("  pad {off:#05x} = {:#010x}", rd(0x0408_4000 + off));
    }
    let g = 0x0420_1000;
    println!(
        "MCU_GPIO0 DIR {:#010x} OUT {:#010x} IN {:#010x}",
        rd(g + 0x10),
        rd(g + 0x14),
        rd(g + 0x20)
    );
    let _ = embassy_k3::tisci::power_on(embassy_k3::tisci::dev::MCU_MCSPI[0]);
    let s = 0x04B0_0000;
    println!(
        "MCSPI SYSCONFIG {:#x} SYSSTATUS {:#x} MODULCTRL {:#x}",
        rd(s + 0x110),
        rd(s + 0x114),
        rd(s + 0x128)
    );
    for ch in 0..4 {
        let b = s + 0x12C + ch * 0x14;
        println!(
            "  ch{ch} CONF {:#010x} STAT {:#x} CTRL {:#x}",
            rd(b),
            rd(b + 4),
            rd(b + 8)
        );
    }
    println!("done");
    loop {
        embassy_k3::remoteproc::poll();
    }
}
