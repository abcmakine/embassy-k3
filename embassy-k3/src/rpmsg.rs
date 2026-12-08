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
//! Use [`Rpmsg`] directly for a single, hand-addressed conversation, or a
//! [`Router`] for several [`Endpoint`]s (e.g. MAVLink and a parameter store),
//! each with its own receive queue and `embedded-io-async` `Read`/`Write`.
//!
//! Message format: `struct rpmsg_hdr` (16 bytes) + payload; name-service
//! announcements go to address 53.

use core::future::poll_fn;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering, fence};
use core::task::Poll;

use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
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

    /// Send `data` from local address `src` to Linux address `dst`, if a buffer is free.
    fn try_send(&mut self, src: u32, dst: u32, data: &[u8]) -> Result<(), Error> {
        if data.len() > MAX_PAYLOAD {
            return Err(Error::TooLarge);
        }
        let Some((head, addr, len)) = self.pop_avail() else {
            return Err(Error::NoBuffer);
        };
        if len < HDR_SIZE + data.len() {
            // Unusable buffer: give it back empty.
            self.push_used(head, 0);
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
        self.push_used(head, (HDR_SIZE + data.len()) as u32);
        self.kick();
        Ok(())
    }

    /// Receive the next message from Linux into `buf` (truncated if longer).
    fn try_recv(&mut self, buf: &mut [u8]) -> Option<Message> {
        let (head, addr, len) = self.pop_avail()?;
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
        self.push_used(head, len as u32);
        self.kick();
        Some(msg)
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
    /// No message from Linux yet, so the peer address is unknown.
    NotConnected,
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
        self.tx.try_send(src, dst, data)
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
        self.rx.try_recv(buf)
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

/// One message queued for an [`Endpoint`].
struct Packet {
    src: u32,
    len: u16,
    data: [u8; MAX_PAYLOAD],
}

const ADDR_FREE: u32 = 0;
const REMOTE_UNKNOWN: u32 = u32::MAX;

struct Slot<M: RawMutex, const Q: usize> {
    addr: AtomicU32,
    dropped: AtomicU32,
    queue: Channel<M, Packet, Q>,
}

impl<M: RawMutex, const Q: usize> Slot<M, Q> {
    const fn new() -> Self {
        Self {
            addr: AtomicU32::new(ADDR_FREE),
            dropped: AtomicU32::new(0),
            queue: Channel::new(),
        }
    }
}

/// Several RPMsg endpoints over the one channel to Linux.
///
/// The router owns the vrings. [`Router::run`] must run in its own task: it
/// sets the channel up and then dispatches every message from Linux to the
/// [`Endpoint`] whose local address it is sent to. Each endpoint has a queue of
/// `Q` messages; when it is full, further messages for it are dropped (counted
/// by [`Endpoint::dropped`]) so that one slow endpoint cannot stall the others.
/// Messages to an unknown address are dropped.
///
/// Memory: `N * Q` messages of [`MAX_PAYLOAD`] bytes.
///
/// ```ignore
/// static ROUTER: Router<CriticalSectionRawMutex, 2, 4> = Router::new();
///
/// #[embassy_executor::task]
/// async fn rpmsg_task() -> ! { ROUTER.run().await }
///
/// let mut ep = ROUTER.endpoint("rpmsg_chrdev", 14).await.unwrap();
/// ep.wait_connection().await;
/// ep.send(b"hello").await.unwrap();
/// ```
pub struct Router<M: RawMutex, const N: usize, const Q: usize> {
    tx: Mutex<M, Option<Vring>>,
    slots: [Slot<M, Q>; N],
}

impl<M: RawMutex, const N: usize, const Q: usize> Default for Router<M, N, Q> {
    fn default() -> Self {
        Self::new()
    }
}

impl<M: RawMutex, const N: usize, const Q: usize> Router<M, N, Q> {
    /// An idle router, for a `static`.
    pub const fn new() -> Self {
        Self {
            tx: Mutex::new(None),
            slots: [const { Slot::new() }; N],
        }
    }

    /// Set the channel up (see [`Rpmsg::new`]) and dispatch incoming messages
    /// forever.
    pub async fn run(&self) -> ! {
        let Rpmsg { tx, mut rx } = Rpmsg::new().await;
        *self.tx.lock().await = Some(tx);
        let mut buf = [0u8; MAX_PAYLOAD];
        loop {
            let m = poll_fn(|cx| {
                RX_WAKER.register(cx.waker());
                match rx.try_recv(&mut buf) {
                    Some(m) => Poll::Ready(m),
                    None => Poll::Pending,
                }
            })
            .await;
            let Some(slot) = self.slots.iter().find(|s| s.addr.load(Ordering::Acquire) == m.dst) else {
                continue;
            };
            let mut p = Packet {
                src: m.src,
                len: m.len as u16,
                data: [0; MAX_PAYLOAD],
            };
            p.data[..m.len].copy_from_slice(&buf[..m.len]);
            if slot.queue.try_send(p).is_err() {
                slot.dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    /// Claim an endpoint at local address `addr` and announce it to Linux's
    /// name service as `name` (`"rpmsg_chrdev"` gives a `/dev/rpmsgN` through
    /// `rpmsg_ctrl`). Waits until [`Router::run`] has set the channel up.
    pub async fn endpoint(&self, name: &str, addr: u32) -> Result<Endpoint<'_, M, Q>, EndpointError> {
        if addr == ADDR_FREE || addr == NS_ADDR || addr == REMOTE_UNKNOWN {
            return Err(EndpointError::InvalidAddress);
        }
        let slot = critical_section::with(|_| {
            if self.slots.iter().any(|s| s.addr.load(Ordering::Acquire) == addr) {
                return Err(EndpointError::AddressInUse);
            }
            let slot = self
                .slots
                .iter()
                .find(|s| s.addr.load(Ordering::Acquire) == ADDR_FREE)
                .ok_or(EndpointError::NoFreeSlot)?;
            slot.queue.clear();
            slot.dropped.store(0, Ordering::Relaxed);
            slot.addr.store(addr, Ordering::Release);
            Ok(slot)
        })?;
        let mut ep = Endpoint {
            tx: &self.tx,
            slot,
            addr,
            remote: REMOTE_UNKNOWN,
            pending: None,
        };
        let mut msg = [0u8; 40];
        let n = name.len().min(31);
        msg[..n].copy_from_slice(&name.as_bytes()[..n]);
        msg[32..36].copy_from_slice(&addr.to_le_bytes());
        msg[36..40].copy_from_slice(&0u32.to_le_bytes()); // RPMSG_NS_CREATE
        ep.send_to(NS_ADDR, &msg).await.map_err(EndpointError::Rpmsg)?;
        Ok(ep)
    }
}

/// Errors from [`Router::endpoint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EndpointError {
    /// 0, 53 (name service) and `u32::MAX` are reserved.
    InvalidAddress,
    /// Another endpoint already uses this address.
    AddressInUse,
    /// All `N` endpoints of the router are taken.
    NoFreeSlot,
    /// The announcement could not be sent.
    Rpmsg(Error),
}

/// A local RPMsg address with its own receive queue. See [`Router`].
///
/// The Linux side is the address of the last message received; Linux opens the
/// conversation (for `rpmsg_chrdev`, the first `write()` to `/dev/rpmsgN`).
/// Implements `embedded-io-async` `Read`/`Write`: a `write` sends at most
/// [`MAX_PAYLOAD`] bytes as one message, a `read` returns bytes of one message
/// (the rest of a message is returned by the next reads).
pub struct Endpoint<'a, M: RawMutex, const Q: usize> {
    tx: &'a Mutex<M, Option<Vring>>,
    slot: &'a Slot<M, Q>,
    addr: u32,
    remote: u32,
    pending: Option<(Packet, usize)>,
}

impl<M: RawMutex, const Q: usize> Endpoint<'_, M, Q> {
    /// Local address.
    pub fn addr(&self) -> u32 {
        self.addr
    }

    /// Linux address of the peer, once a message has been received.
    pub fn remote(&self) -> Option<u32> {
        (self.remote != REMOTE_UNKNOWN).then_some(self.remote)
    }

    /// Messages dropped because the receive queue was full.
    pub fn dropped(&self) -> u32 {
        self.slot.dropped.load(Ordering::Relaxed)
    }

    /// Wait until Linux has sent the first message (which tells the peer's
    /// address). The message stays queued for [`Endpoint::recv`].
    pub async fn wait_connection(&mut self) {
        if self.remote != REMOTE_UNKNOWN || self.pending.is_some() {
            return;
        }
        let p = self.slot.queue.receive().await;
        self.remote = p.src;
        self.pending = Some((p, 0));
    }

    /// Receive one message into `buf`; returns its length (truncated to
    /// `buf.len()`, the rest is discarded).
    pub async fn recv(&mut self, buf: &mut [u8]) -> usize {
        let (p, pos) = match self.pending.take() {
            Some(x) => x,
            None => (self.slot.queue.receive().await, 0),
        };
        self.remote = p.src;
        let n = (p.len as usize - pos).min(buf.len());
        buf[..n].copy_from_slice(&p.data[pos..pos + n]);
        n
    }

    /// Send `data` (at most [`MAX_PAYLOAD`] bytes) to the peer. Fails with
    /// [`Error::NotConnected`] before the first message from Linux.
    pub async fn send(&mut self, data: &[u8]) -> Result<(), Error> {
        if self.remote == REMOTE_UNKNOWN {
            return Err(Error::NotConnected);
        }
        self.send_to(self.remote, data).await
    }

    async fn send_to(&mut self, dst: u32, data: &[u8]) -> Result<(), Error> {
        if data.len() > MAX_PAYLOAD {
            return Err(Error::TooLarge);
        }
        // Wait for `run` to set the channel up.
        let mut tx = loop {
            let g = self.tx.lock().await;
            if g.is_some() {
                break g;
            }
            drop(g);
            embassy_time::Timer::after_millis(1).await;
        };
        // Holding the lock: only one task waits for a free buffer at a time.
        let ring = tx.as_mut().unwrap();
        poll_fn(|cx| {
            TX_WAKER.register(cx.waker());
            match ring.try_send(self.addr, dst, data) {
                Err(Error::NoBuffer) => Poll::Pending,
                r => Poll::Ready(r),
            }
        })
        .await
    }
}

impl<M: RawMutex, const Q: usize> Drop for Endpoint<'_, M, Q> {
    /// Free the address. Linux keeps its side of the channel until the core
    /// stops (no name-service destroy message is sent).
    fn drop(&mut self) {
        self.slot.addr.store(ADDR_FREE, Ordering::Release);
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Error::TooLarge => "message larger than MAX_PAYLOAD",
            Error::NoBuffer => "no free rpmsg buffer",
            Error::NotConnected => "peer address not known yet",
        })
    }
}

impl core::error::Error for Error {}

impl embedded_io_async::Error for Error {
    fn kind(&self) -> embedded_io_async::ErrorKind {
        match self {
            Error::TooLarge => embedded_io_async::ErrorKind::InvalidInput,
            Error::NoBuffer => embedded_io_async::ErrorKind::OutOfMemory,
            Error::NotConnected => embedded_io_async::ErrorKind::NotConnected,
        }
    }
}

impl<M: RawMutex, const Q: usize> embedded_io_async::ErrorType for Endpoint<'_, M, Q> {
    type Error = Error;
}

impl<M: RawMutex, const Q: usize> embedded_io_async::Read for Endpoint<'_, M, Q> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        let (p, pos) = match self.pending.take() {
            Some(x) => x,
            None => (self.slot.queue.receive().await, 0),
        };
        self.remote = p.src;
        let n = (p.len as usize - pos).min(buf.len());
        buf[..n].copy_from_slice(&p.data[pos..pos + n]);
        if pos + n < p.len as usize {
            self.pending = Some((p, pos + n));
        }
        Ok(n)
    }
}

impl<M: RawMutex, const Q: usize> embedded_io_async::Write for Endpoint<'_, M, Q> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        let n = buf.len().min(MAX_PAYLOAD);
        self.send(&buf[..n]).await?;
        Ok(n)
    }

    /// Every `write` is handed to Linux immediately; nothing to flush.
    async fn flush(&mut self) -> Result<(), Error> {
        Ok(())
    }
}
