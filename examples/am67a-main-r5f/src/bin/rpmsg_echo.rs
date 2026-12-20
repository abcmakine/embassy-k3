// SPDX-License-Identifier: Apache-2.0
//! RPMsg echo: announces "rpmsg_chrdev" at address 14 and echoes every
//! message back to its sender (prefixed with "echo: ").
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_k3::executor::Executor;
use embassy_k3::println;
use embassy_k3::rpmsg::{Rpmsg, MAX_PAYLOAD};
use static_cell::StaticCell;

const LOCAL_ADDR: u32 = 14;

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::init(Default::default());
    static EXECUTOR: StaticCell<Executor> = StaticCell::new();
    EXECUTOR.init(Executor::new()).run(|spawner| spawner.spawn(main_task(spawner).unwrap()))
}

#[embassy_executor::task]
async fn main_task(_spawner: Spawner) {
    println!("rpmsg: waiting for Linux virtio DRIVER_OK");
    let mut rp = Rpmsg::new().await;
    let ((tx_da, tx_id), (rx_da, rx_id)) = rp.info();
    println!("rpmsg: vring0 (tx) @{tx_da:#x} id {tx_id}, vring1 (rx) @{rx_da:#x} id {rx_id}");
    match rp.announce("rpmsg_chrdev", LOCAL_ADDR).await {
        Ok(()) => println!("rpmsg: announced rpmsg_chrdev @{LOCAL_ADDR}"),
        Err(e) => println!("rpmsg: announce failed {e:?}"),
    }
    let mut buf = [0u8; MAX_PAYLOAD];
    let mut out = [0u8; MAX_PAYLOAD];
    let mut count = 0u32;
    loop {
        let m = rp.recv(&mut buf).await;
        count += 1;
        let n = (m.len + 6).min(MAX_PAYLOAD);
        out[..6].copy_from_slice(b"echo: ");
        out[6..n].copy_from_slice(&buf[..n - 6]);
        if let Err(e) = rp.send(LOCAL_ADDR, m.src, &out[..n]).await {
            println!("rpmsg: send failed {e:?}");
        }
        if count <= 3 || count % 1000 == 0 {
            println!("rpmsg: #{count} {} bytes from {}", m.len, m.src);
        }
    }
}
