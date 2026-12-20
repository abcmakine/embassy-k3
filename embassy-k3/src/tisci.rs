// SPDX-License-Identifier: Apache-2.0
//! TISCI client: power and clock requests to the Device Manager (DM) firmware.
//!
//! Messages travel through the DMASS secure proxy. Each host has its own
//! threads; this core uses the non-secure MAIN R5 context.
//!
//! Sources (TI MCU+ SDK for K3, `source/drivers/sciclient`):
//! - `include/tisci/j722s/tisci_hosts.h`, `tisci_sec_proxy.h`, `tisci_devices.h`
//! - `include/tisci/tisci_protocol.h`, `include/tisci/pm/tisci_pm_device.h`
//! - `soc/j722s/sciclient_soc_priv.c` (secure proxy instance)
//!
//! The client is blocking and polled; requests take a few tens of microseconds.

use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU8, Ordering};

use crate::gtc;

/// DMASS0 secure proxy: per-thread message buffers.
const PROXY_TARGET: usize = 0x4D00_0000;
/// DMASS0 secure proxy: per-thread real-time status.
const PROXY_RT: usize = 0x4A60_0000;
const THREAD_STRIDE: usize = 0x1000;
/// Message words live at offsets 0x04..=0x3C; writing (reading) 0x3C sends (completes) it.
const DATA_FIRST: usize = 0x04;
const DATA_LAST: usize = 0x3C;
/// Largest message, in bytes.
pub const MAX_MSG: usize = DATA_LAST + 4 - DATA_FIRST;

/// `TISCI_HOST_ID_MAIN_0_R5_1` (non-secure context of the MAIN R5F).
pub const HOST_ID: u8 = 38;
const TX_THREAD: usize = 7; // TISCI_SEC_PROXY_MAIN_0_R5_1_WRITE_LOW_PRIORITY_THREAD_ID
const RX_THREAD: usize = 6; // TISCI_SEC_PROXY_MAIN_0_R5_1_READ_RESPONSE_THREAD_ID

const MSG_VERSION: u16 = 0x0002;
const MSG_SET_DEVICE: u16 = 0x0200;
const MSG_GET_DEVICE: u16 = 0x0201;
const MSG_SET_CLOCK_PARENT: u16 = 0x0102;
const MSG_SET_CLOCK_FREQ: u16 = 0x010C;
const MSG_GET_CLOCK_FREQ: u16 = 0x010E;

const FLAG_REQ_ACK_ON_PROCESSED: u32 = 1 << 1;
const FLAG_RESP_ACK: u32 = 1 << 1;

/// `TISCI_MSG_FLAG_DEVICE_EXCLUSIVE`: only this host may use the device.
pub const FLAG_DEVICE_EXCLUSIVE: u32 = 1 << 10;

/// Device IDs (`tisci_devices.h`, J722S).
pub mod dev {
    pub const TIMER: [u32; 8] = [36, 37, 38, 39, 40, 41, 42, 43];
    pub const ECAP: [u32; 3] = [51, 52, 53];
    pub const WKUP_GTC0: u32 = 61;
    pub const GPIO0: u32 = 77;
    pub const GPIO1: u32 = 78;
    pub const MCU_GPIO0: u32 = 79;
    pub const EPWM: [u32; 3] = [86, 87, 88];
    pub const MAILBOX0: u32 = 96;
    pub const MCAN0: u32 = 98;
    pub const I2C: [u32; 5] = [102, 103, 104, 105, 257];
    pub const MCU_I2C0: u32 = 106;
    pub const WKUP_I2C0: u32 = 107;
    pub const MCSPI: [u32; 3] = [141, 142, 143];
    pub const UART: [u32; 7] = [146, 152, 153, 154, 155, 156, 158];
    pub const MCU_MCSPI: [u32; 2] = [147, 148];
    pub const MCU_UART0: u32 = 149;
    pub const MCU_MCAN: [u32; 2] = [188, 189];
    pub const R5FSS0_CORE0: u32 = 262;
}

/// Device software state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum DeviceState {
    AutoOff = 0,
    Retention = 1,
    On = 2,
}

/// TISCI errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The secure proxy thread reported an error.
    Proxy,
    /// No response in time.
    Timeout,
    /// The firmware answered with a NAK.
    Nak,
    /// Response did not match the request.
    BadResponse,
}

static SEQ: AtomicU8 = AtomicU8::new(0);

fn status(thread: usize) -> u32 {
    // SAFETY: secure proxy RT status register of our own thread.
    unsafe { read_volatile((PROXY_RT + thread * THREAD_STRIDE) as *const u32) }
}

fn data(thread: usize, offset: usize) -> *mut u32 {
    (PROXY_TARGET + thread * THREAD_STRIDE + offset) as *mut u32
}

fn wait(thread: usize, timeout_us: u64) -> Result<(), Error> {
    let deadline = gtc::now() + timeout_us * 200;
    loop {
        let s = status(thread);
        if s & (1 << 31) != 0 {
            return Err(Error::Proxy);
        }
        if s & 0xFF != 0 {
            return Ok(());
        }
        if gtc::now() > deadline {
            return Err(Error::Timeout);
        }
    }
}

/// Send `req` (header included) and receive the response into `resp`.
///
/// Fills in the header's host, sequence and flags.
pub fn transfer(req: &mut [u8], resp: &mut [u8; MAX_MSG]) -> Result<(), Error> {
    assert!(req.len() >= 8 && req.len() <= MAX_MSG);
    let seq = SEQ.fetch_add(1, Ordering::Relaxed);
    req[2] = HOST_ID;
    req[3] = seq;
    let flags = u32::from_le_bytes(req[4..8].try_into().unwrap()) | FLAG_REQ_ACK_ON_PROCESSED;
    req[4..8].copy_from_slice(&flags.to_le_bytes());

    critical_section::with(|_| {
        // Drop stale responses (e.g. from a previous run of the core).
        while status(RX_THREAD) & 0xFF != 0 {
            // SAFETY: reading the last word completes (discards) the message.
            unsafe { read_volatile(data(RX_THREAD, DATA_LAST)) };
        }

        // TX: the count is the number of free slots.
        wait(TX_THREAD, 10_000)?;
        let mut words = [0u32; MAX_MSG / 4];
        for (i, b) in req.iter().enumerate() {
            words[i / 4] |= (*b as u32) << (8 * (i % 4));
        }
        for (i, w) in words.iter().enumerate() {
            // SAFETY: our TX thread buffer; the last word (0x3C) triggers the send.
            unsafe { write_volatile(data(TX_THREAD, DATA_FIRST + 4 * i), *w) };
        }

        wait(RX_THREAD, 100_000)?;
        for i in 0..MAX_MSG / 4 {
            // SAFETY: our RX thread buffer; reading 0x3C completes the read.
            let w = unsafe { read_volatile(data(RX_THREAD, DATA_FIRST + 4 * i)) };
            resp[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        Ok(())
    })?;

    let rtype = u16::from_le_bytes([resp[0], resp[1]]);
    let rflags = u32::from_le_bytes(resp[4..8].try_into().unwrap());
    if rtype != u16::from_le_bytes([req[0], req[1]]) || resp[3] != seq {
        return Err(Error::BadResponse);
    }
    if rflags & FLAG_RESP_ACK == 0 {
        return Err(Error::Nak);
    }
    Ok(())
}

fn header(ty: u16, flags: u32) -> [u8; 8] {
    let mut h = [0u8; 8];
    h[0..2].copy_from_slice(&ty.to_le_bytes());
    h[4..8].copy_from_slice(&flags.to_le_bytes());
    h
}

/// Firmware version.
#[derive(Clone, Copy, Debug)]
pub struct Version {
    pub description: [u8; 32],
    pub revision: u16,
    pub abi_major: u8,
    pub abi_minor: u8,
}

impl Version {
    /// The description as text.
    pub fn description(&self) -> &str {
        let n = self.description.iter().position(|&b| b == 0).unwrap_or(32);
        core::str::from_utf8(&self.description[..n]).unwrap_or("?")
    }
}

/// `TISCI_MSG_VERSION`.
pub fn version() -> Result<Version, Error> {
    let mut req = header(MSG_VERSION, 0);
    let mut resp = [0u8; MAX_MSG];
    transfer(&mut req, &mut resp)?;
    let mut description = [0u8; 32];
    description.copy_from_slice(&resp[8..40]);
    Ok(Version {
        description,
        revision: u16::from_le_bytes([resp[40], resp[41]]),
        abi_major: resp[42],
        abi_minor: resp[43],
    })
}

/// `TISCI_MSG_SET_DEVICE`: request a device state. `flags` e.g. [`FLAG_DEVICE_EXCLUSIVE`].
pub fn set_device(id: u32, state: DeviceState, flags: u32) -> Result<(), Error> {
    let mut req = [0u8; 17];
    req[..8].copy_from_slice(&header(MSG_SET_DEVICE, flags));
    req[8..12].copy_from_slice(&id.to_le_bytes());
    req[16] = state as u8;
    let mut resp = [0u8; MAX_MSG];
    transfer(&mut req, &mut resp)
}

/// Make sure a device is powered: request it (shared) and, if the firmware
/// refuses because another host (usually Linux) holds it exclusively, accept
/// it as long as it is on.
pub fn power_on(id: u32) -> Result<(), Error> {
    match set_device(id, DeviceState::On, 0) {
        Ok(()) => Ok(()),
        Err(Error::Nak) if get_device(id)?.current_state == 1 => Ok(()),
        Err(e) => Err(e),
    }
}

/// Device state as seen by the firmware.
#[derive(Clone, Copy, Debug)]
pub struct DeviceStatus {
    pub context_loss_count: u32,
    pub resets: u32,
    pub programmed_state: u8,
    /// 0 = off, 1 = on, 2 = transitioning.
    pub current_state: u8,
}

/// `TISCI_MSG_GET_DEVICE`.
pub fn get_device(id: u32) -> Result<DeviceStatus, Error> {
    let mut req = [0u8; 12];
    req[..8].copy_from_slice(&header(MSG_GET_DEVICE, 0));
    req[8..12].copy_from_slice(&id.to_le_bytes());
    let mut resp = [0u8; MAX_MSG];
    transfer(&mut req, &mut resp)?;
    let u32_at = |o: usize| u32::from_le_bytes(resp[o..o + 4].try_into().unwrap());
    Ok(DeviceStatus {
        context_loss_count: u32_at(8),
        resets: u32_at(12),
        programmed_state: resp[16],
        current_state: resp[17],
    })
}

/// `TISCI_MSG_GET_CLOCK_FREQ`: current frequency of clock `clk` of device `id`, in Hz.
pub fn get_clock_freq(id: u32, clk: u32) -> Result<u64, Error> {
    // req: id u32, clk u8 (clk >= 255: clk u8 = 255, clk32 u32)
    let mut req = [0u8; 17];
    req[..8].copy_from_slice(&header(MSG_GET_CLOCK_FREQ, 0));
    req[8..12].copy_from_slice(&id.to_le_bytes());
    if clk < 255 {
        req[12] = clk as u8;
    } else {
        req[12] = 255;
        req[13..17].copy_from_slice(&clk.to_le_bytes());
    }
    let mut resp = [0u8; MAX_MSG];
    transfer(&mut req, &mut resp)?;
    Ok(u64::from_le_bytes(resp[8..16].try_into().unwrap()))
}

/// `TISCI_MSG_SET_CLOCK_FREQ`: ask for a frequency within `[min, max]`, close to `target`.
pub fn set_clock_freq(id: u32, clk: u32, min: u64, target: u64, max: u64) -> Result<(), Error> {
    // req: id u32, min u64, target u64, max u64, clk u8, clk32 u32
    let mut req = [0u8; 41];
    req[..8].copy_from_slice(&header(MSG_SET_CLOCK_FREQ, 0));
    req[8..12].copy_from_slice(&id.to_le_bytes());
    req[12..20].copy_from_slice(&min.to_le_bytes());
    req[20..28].copy_from_slice(&target.to_le_bytes());
    req[28..36].copy_from_slice(&max.to_le_bytes());
    if clk < 255 {
        req[36] = clk as u8;
    } else {
        req[36] = 255;
        req[37..41].copy_from_slice(&clk.to_le_bytes());
    }
    let mut resp = [0u8; MAX_MSG];
    transfer(&mut req, &mut resp)
}

/// `TISCI_MSG_SET_CLOCK_PARENT`.
pub fn set_clock_parent(id: u32, clk: u32, parent: u32) -> Result<(), Error> {
    // req: id u32, clk u8, parent u8, clk32 u32, parent32 u32
    let mut req = [0u8; 22];
    req[..8].copy_from_slice(&header(MSG_SET_CLOCK_PARENT, 0));
    req[8..12].copy_from_slice(&id.to_le_bytes());
    if clk < 255 && parent < 255 {
        req[12] = clk as u8;
        req[13] = parent as u8;
    } else {
        req[12] = 255;
        req[13] = 255;
        req[14..18].copy_from_slice(&clk.to_le_bytes());
        req[18..22].copy_from_slice(&parent.to_le_bytes());
    }
    let mut resp = [0u8; MAX_MSG];
    transfer(&mut req, &mut resp)
}
