//! Device ID: prints the JTAG ID and the eFuse MAC used as unique ID
//! (compare with the Linux Ethernet address).
#![no_std]
#![no_main]

use embassy_k3::{println, uid};

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::init(Default::default());
    let u = uid::uid();
    println!("jtag_id {:#010x}", uid::jtag_id());
    println!(
        "uid {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
        u[0], u[1], u[2], u[3], u[4], u[5]
    );
    loop {
        embassy_k3::remoteproc::poll();
    }
}
