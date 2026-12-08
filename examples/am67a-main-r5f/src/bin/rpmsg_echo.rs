//! RPMsg echo with two endpoints on one [`Router`]:
//!
//! - address 14: echoes each message prefixed with "echo: " (message API)
//! - address 15: plain byte echo through `embedded-io-async` `Read`/`Write`
//!
//! Both are announced as "rpmsg_chrdev"; test from Linux with
//! `tools/rpmsg_test.py [count] [14|15]`.
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_k3::executor::Executor;
use embassy_k3::println;
use embassy_k3::rpmsg::{MAX_PAYLOAD, Router};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embedded_io_async::{Read, Write};
use static_cell::StaticCell;

static ROUTER: Router<CriticalSectionRawMutex, 2, 4> = Router::new();

#[aarch32_rt::entry]
fn main() -> ! {
    embassy_k3::init(Default::default());
    static EXECUTOR: StaticCell<Executor> = StaticCell::new();
    EXECUTOR
        .init(Executor::new())
        .run(|spawner| spawner.spawn(main_task(spawner).unwrap()))
}

#[embassy_executor::task]
async fn router_task() -> ! {
    ROUTER.run().await
}

#[embassy_executor::task]
async fn prefix_echo() {
    let mut ep = ROUTER.endpoint("rpmsg_chrdev", 14).await.unwrap();
    println!("rpmsg: endpoint 14 announced");
    ep.wait_connection().await;
    println!("rpmsg: 14 connected to {:?}", ep.remote());
    let mut buf = [0u8; MAX_PAYLOAD];
    let mut out = [0u8; MAX_PAYLOAD];
    let mut count = 0u32;
    loop {
        let len = ep.recv(&mut buf).await;
        count += 1;
        let n = (len + 6).min(MAX_PAYLOAD);
        out[..6].copy_from_slice(b"echo: ");
        out[6..n].copy_from_slice(&buf[..n - 6]);
        if let Err(e) = ep.send(&out[..n]).await {
            println!("rpmsg: 14 send failed {e:?}");
        }
        if count.is_multiple_of(1000) {
            println!("rpmsg: 14 #{count}, dropped {}", ep.dropped());
        }
    }
}

#[embassy_executor::task]
async fn stream_echo() {
    let mut ep = ROUTER.endpoint("rpmsg_chrdev", 15).await.unwrap();
    println!("rpmsg: endpoint 15 announced");
    let mut buf = [0u8; 64];
    let mut total = 0usize;
    loop {
        match ep.read(&mut buf).await {
            Ok(n) => {
                total += n;
                if let Err(e) = ep.write_all(&buf[..n]).await {
                    println!("rpmsg: 15 write failed {e:?}");
                }
            }
            Err(e) => println!("rpmsg: 15 read failed {e:?}"),
        }
        if total >= 32_000 {
            println!("rpmsg: 15 echoed {total} bytes, dropped {}", ep.dropped());
            total = 0;
        }
    }
}

#[embassy_executor::task]
async fn main_task(spawner: Spawner) {
    println!("rpmsg: waiting for Linux virtio DRIVER_OK");
    spawner.spawn(router_task().unwrap());
    spawner.spawn(prefix_echo().unwrap());
    spawner.spawn(stream_echo().unwrap());
}
