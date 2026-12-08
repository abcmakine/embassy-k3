//! RPMsg over virtio (remote side), compatible with Linux `virtio_rpmsg_bus`.
//!
//! Linux owns both vrings and their buffers (in the core's DMA carve-out,
//! which the MPU maps non-cacheable). This core only consumes `avail` entries
//! and produces `used` entries:
//!
//! - vring 0: this core -> Linux. Linux posts empty buffers; we fill one and
//!   return it through the used ring.
//! - vring 1: Linux -> this core. Linux posts filled buffers; we read and
//!   return them.
//!
//! Notifications go through the remoteproc mailbox: the message value is the
//! vring's notify ID (both directions).
//!
//! The mailbox is served in FIQ context, where waking tasks is not allowed.
//! A vring kick therefore only pends a software IRQ ([`RPMSG_SOFT_IRQ`]),
//! whose handler wakes the receiving task.
//!
//! Message format: `struct rpmsg_hdr` (16 bytes) + payload; name-service
//! announcements go to address 53.

use core::future::poll_fn;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, Ordering, fence};
use core::task::Poll;

use embassy_sync::waitqueue::AtomicWaker;

use crate::{remoteproc, rsc_table, vim};

/// Software interrupt used to wake RPMsg tasks from the mailbox FIQ.
pub const RPMSG_SOFT_IRQ: u16 = 253;

/// Linux rpmsg buffer size (`MAX_RPMSG_BUF_SIZE`).
pub const BUF_SIZE: usize = 512;
const HDR_SIZE: usize = 16;
/// Largest payload.
pub const MAX_PAYLOAD: usize = BUF_SIZE - HDR_SIZE;

/// Name-service address on Linux.
const NS_ADDR: u32 = 53;
const VIRTIO_CONFIG_S_DRIVER_OK: u8 = 4;
const VRING_AVAIL_F_NO_INTERRUPT: u16 = 1;

static RX_WAKER: AtomicWaker = AtomicWaker::new();
static TX_WAKER: AtomicWaker = AtomicWaker::new();
static TAKEN: AtomicBool = AtomicBool::new(false);

/// Called from the mailbox handler (FIQ) for vring notifications.
pub(crate) fn on_kick_fiq() {
    vim::pend(RPMSG_SOFT_IRQ);
}

fn on_soft_irq() {
    RX_WAKER.wake();
    TX_WAKER.wake();
}

#[derive(Clone, Copy)]
struct Vring {
    num: u16,
    desc: usize,
    avail: usize,
    used: usize,
    notifyid: u32,
    last_avail: u16,
}

impl Vring {
    fn new(i: usize) -> Self {
        let (da, num, align, notifyid) = rsc_table::vring(i);
        let da = da as usize;
        let num_u = num as usize;
        let desc = da;
        let avail = da + 16 * num_u;
        let used = (avail + 4 + 2 * num_u + 2 + align as usize - 1) & !(align as usize - 1);
        Self {
            num: num as u16,
            desc,
            avail,
            used,
            notifyid,
            last_avail: 0,
        }
    }

    fn r16(addr: usize) -> u16 {
        // SAFETY: vring memory in the non-cacheable DMA carve-out.
        unsafe { read_volatile(addr as *const u16) }
    }
    fn w16(addr: usize, v: u16) {
        // SAFETY: as above.
        unsafe { write_volatile(addr as *mut u16, v) }
    }
    fn r32(addr: usize) -> u32 {
        // SAFETY: as above.
        unsafe { read_volatile(addr as *const u32) }
    }
    fn w32(addr: usize, v: u32) {
        // SAFETY: as above.
        unsafe { write_volatile(addr as *mut u32, v) }
    }

    /// Next available descriptor: (head index, buffer address, buffer length).
    fn pop_avail(&mut self) -> Option<(u16, usize, usize)> {
        let avail_idx = Self::r16(self.avail + 2);
        if avail_idx == self.last_avail {
            return None;
        }
        fence(Ordering::Acquire);
        let head = Self::r16(self.avail + 4 + 2 * (self.last_avail % self.num) as usize);
        self.last_avail = self.last_avail.wrapping_add(1);
        let d = self.desc + 16 * head as usize;
        // desc: addr u64, len u32, flags u16, next u16
        let addr = Self::r32(d) as usize;
        let len = Self::r32(d + 8) as usize;
        Some((head, addr, len))
    }

    fn push_used(&mut self, head: u16, len: u32) {
        let used_idx = Self::r16(self.used + 2);
        let e = self.used + 4 + 8 * (used_idx % self.num) as usize;
        Self::w32(e, head as u32);
        Self::w32(e + 4, len);
        fence(Ordering::Release);
        aarch32_cpu::asm::dsb();
        Self::w16(self.used + 2, used_idx.wrapping_add(1));
        aarch32_cpu::asm::dsb();
    }

    fn kick(&self) {
        if Self::r16(self.avail) & VRING_AVAIL_F_NO_INTERRUPT == 0 {
            remoteproc::notify(self.notifyid);
        }
    }
}

/// A received message (payload copied out of the shared buffer).
#[derive(Clone, Copy, Debug)]
pub struct Message {
    pub src: u32,
    pub dst: u32,
    pub len: usize,
}

/// RPMsg errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Payload larger than [`MAX_PAYLOAD`].
    TooLarge,
    /// Linux has not posted a free buffer.
    NoBuffer,
}

/// The RPMsg channel to Linux.
pub struct Rpmsg {
    tx: Vring,
    rx: Vring,
}

impl Rpmsg {
    /// Wait until Linux has set up the virtio device (`DRIVER_OK`), then take
    /// over the vrings. Requires [`crate::init`] (mailbox FIQ).
    pub async fn new() -> Self {
        if TAKEN.swap(true, Ordering::AcqRel) {
            panic!("Rpmsg already taken");
        }
        vim::register(RPMSG_SOFT_IRQ, vim::Trigger::Pulse, 6, on_soft_irq);
        // Linux sets DRIVER_OK shortly after starting the core; it does not kick for it.
        while rsc_table::vdev_status() & VIRTIO_CONFIG_S_DRIVER_OK == 0 {
            embassy_time::Timer::after_millis(1).await;
        }
        Self {
            tx: Vring::new(0),
            rx: Vring::new(1),
        }
    }

    /// vring addresses and notify IDs, for diagnostics: ((tx da, id), (rx da, id)).
    pub fn info(&self) -> ((usize, u32), (usize, u32)) {
        ((self.tx.desc, self.tx.notifyid), (self.rx.desc, self.rx.notifyid))
    }

    /// Send `data` from local address `src` to Linux address `dst`, if a buffer is free.
    pub fn try_send(&mut self, src: u32, dst: u32, data: &[u8]) -> Result<(), Error> {
        if data.len() > MAX_PAYLOAD {
            return Err(Error::TooLarge);
        }
        let Some((head, addr, len)) = self.tx.pop_avail() else {
            return Err(Error::NoBuffer);
        };
        if len < HDR_SIZE + data.len() {
            // Unusable buffer: give it back empty.
            self.tx.push_used(head, 0);
            return Err(Error::TooLarge);
        }
        // SAFETY: buffer handed to us by Linux, `len` bytes long, non-cacheable.
        unsafe {
            write_volatile(addr as *mut u32, src);
            write_volatile((addr + 4) as *mut u32, dst);
            write_volatile((addr + 8) as *mut u32, 0);
            write_volatile((addr + 12) as *mut u16, data.len() as u16);
            write_volatile((addr + 14) as *mut u16, 0);
            core::ptr::copy_nonoverlapping(data.as_ptr(), (addr + HDR_SIZE) as *mut u8, data.len());
        }
        self.tx.push_used(head, (HDR_SIZE + data.len()) as u32);
        self.tx.kick();
        Ok(())
    }

    /// Send, waiting for a free buffer.
    pub async fn send(&mut self, src: u32, dst: u32, data: &[u8]) -> Result<(), Error> {
        poll_fn(|cx| {
            TX_WAKER.register(cx.waker());
            match self.try_send(src, dst, data) {
                Err(Error::NoBuffer) => Poll::Pending,
                r => Poll::Ready(r),
            }
        })
        .await
    }

    /// Announce a service to Linux's name service, e.g. `"rpmsg_chrdev"` for
    /// the `rpmsg_char` driver / TI `ti-rpmsg-char` library.
    pub async fn announce(&mut self, name: &str, addr: u32) -> Result<(), Error> {
        let mut msg = [0u8; 40];
        let n = name.len().min(31);
        msg[..n].copy_from_slice(&name.as_bytes()[..n]);
        msg[32..36].copy_from_slice(&addr.to_le_bytes());
        msg[36..40].copy_from_slice(&0u32.to_le_bytes()); // RPMSG_NS_CREATE
        self.send(addr, NS_ADDR, &msg).await
    }

    /// Receive the next message from Linux into `buf` (truncated if longer).
    pub fn try_recv(&mut self, buf: &mut [u8]) -> Option<Message> {
        let (head, addr, len) = self.rx.pop_avail()?;
        let msg = if len >= HDR_SIZE {
            // SAFETY: buffer handed to us by Linux, `len` bytes long, non-cacheable.
            unsafe {
                let src = read_volatile(addr as *const u32);
                let dst = read_volatile((addr + 4) as *const u32);
                let plen = (read_volatile((addr + 12) as *const u16) as usize).min(len - HDR_SIZE);
                let n = plen.min(buf.len());
                core::ptr::copy_nonoverlapping((addr + HDR_SIZE) as *const u8, buf.as_mut_ptr(), n);
                Message { src, dst, len: n }
            }
        } else {
            Message { src: 0, dst: 0, len: 0 }
        };
        self.rx.push_used(head, len as u32);
        self.rx.kick();
        Some(msg)
    }

    /// Wait for the next message from Linux.
    pub async fn recv(&mut self, buf: &mut [u8]) -> Message {
        poll_fn(|cx| {
            RX_WAKER.register(cx.waker());
            match self.try_recv(buf) {
                Some(m) => Poll::Ready(m),
                None => Poll::Pending,
            }
        })
        .await
    }
}
