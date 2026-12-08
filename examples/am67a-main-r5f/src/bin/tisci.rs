//! TISCI smoke test: firmware version, device power and clock queries.
#![no_std]
#![no_main]

use embassy_k3::println;
use embassy_k3::tisci::{self, DeviceState, dev};

fn show(name: &str, id: u32) {
    match tisci::get_device(id) {
        Ok(s) => println!(
            "  {name:<12} id={id:<3} programmed={} current={}",
            s.programmed_state, s.current_state
        ),
        Err(e) => println!("  {name:<12} id={id:<3} error {e:?}"),
    }
}

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::trace::init();
    match tisci::version() {
        Ok(v) => println!(
            "TISCI: '{}' rev {} ABI {}.{}",
            v.description(),
            v.revision,
            v.abi_major,
            v.abi_minor
        ),
        Err(e) => println!("TISCI version error: {e:?}"),
    }

    println!("before:");
    show("TIMER2", dev::TIMER[2]);
    show("MCU_MCSPI0", dev::MCU_MCSPI[0]);

    for (name, id) in [("TIMER2", dev::TIMER[2]), ("MCU_MCSPI0", dev::MCU_MCSPI[0])] {
        if let Err(e) = tisci::set_device(id, DeviceState::On, 0) {
            println!("set {name} on: {e:?}");
        }
    }

    println!("after:");
    show("TIMER2", dev::TIMER[2]);
    show("MCU_MCSPI0", dev::MCU_MCSPI[0]);
    for clk in 0..4 {
        if let Ok(hz) = tisci::get_clock_freq(dev::MCU_MCSPI[0], clk) {
            println!("  MCU_MCSPI0 clk{clk} = {hz} Hz");
        }
    }
    for clk in 0..4 {
        if let Ok(hz) = tisci::get_clock_freq(dev::TIMER[2], clk) {
            println!("  TIMER2 clk{clk} = {hz} Hz");
        }
    }
    println!(
        "TIMER2 rev {:#x}",
        embassy_k3::dmtimer::DmTimer::new(embassy_k3::dmtimer::Instance::Timer2).revision()
    );
    println!("done");
    loop {
        embassy_k3::remoteproc::poll();
    }
}
