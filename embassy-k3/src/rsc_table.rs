//! remoteproc resource table.
//!
//! Linux finds it through the `.resource_table` ELF section, processes it,
//! and copies it (with the vring addresses and notify IDs it allocated) to the
//! table's load address before starting the core. The firmware therefore reads
//! the vdev part back at run time with volatile accesses.
//!
//! Entries:
//! - VDEV (virtio rpmsg) with two vrings, used by [`crate::rpmsg`]
//! - TRACE: `/sys/kernel/debug/remoteproc/remoteprocN/trace0`
//!
//! Format: `include/linux/remoteproc.h`; values as in TI's MCU+ SDK Linux
//! resource table (`ipc_v0_config.c.xdt`).

use core::cell::UnsafeCell;
use core::mem::offset_of;
use core::ptr::{addr_of, read_volatile};

use crate::layout;

const RSC_VDEV: u32 = 3;
const RSC_TRACE: u32 = 2;
const VIRTIO_ID_RPMSG: u32 = 7;
/// `VIRTIO_RPMSG_F_NS`: name-service announcements supported.
const VIRTIO_RPMSG_F_NS: u32 = 1;
/// Let Linux choose the vring address.
const VRING_ADDR_ANY: u32 = 0xFFFF_FFFF;

/// Number of buffers per vring.
pub const VRING_NUM: u32 = 256;
/// Vring alignment.
pub const VRING_ALIGN: u32 = 4096;

/// `struct fw_rsc_trace`
#[repr(C)]
pub struct FwRscTrace {
    pub ty: u32,
    pub da: u32,
    pub len: u32,
    pub reserved: u32,
    pub name: [u8; 32],
}

/// `struct fw_rsc_vdev_vring`
#[repr(C)]
pub struct FwRscVdevVring {
    pub da: u32,
    pub align: u32,
    pub num: u32,
    pub notifyid: u32,
    pub pa: u32,
}

/// `struct fw_rsc_vdev` (with its two vrings)
#[repr(C)]
pub struct FwRscVdev {
    pub ty: u32,
    pub id: u32,
    pub notifyid: u32,
    pub dfeatures: u32,
    pub gfeatures: u32,
    pub config_len: u32,
    pub status: u8,
    pub num_of_vrings: u8,
    pub reserved: [u8; 2],
    pub vring: [FwRscVdevVring; 2],
}

/// The resource table.
#[repr(C)]
pub struct ResourceTable {
    pub ver: u32,
    pub num: u32,
    pub reserved: [u32; 2],
    pub offset: [u32; 2],
    pub vdev: FwRscVdev,
    pub trace: FwRscTrace,
}

const fn name32(s: &str) -> [u8; 32] {
    let mut out = [0u8; 32];
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() && i < 31 {
        out[i] = b[i];
        i += 1;
    }
    out
}

/// Wrapper so the table can live in a `static` while Linux writes into it.
#[repr(transparent)]
pub struct Shared(UnsafeCell<ResourceTable>);
// SAFETY: only read with volatile accesses; Linux is the only writer.
unsafe impl Sync for Shared {}

/// The resource table. Referenced from [`crate::trace::init`] so the linker keeps it.
#[used]
#[unsafe(link_section = ".resource_table")]
pub static RESOURCE_TABLE: Shared = Shared(UnsafeCell::new(ResourceTable {
    ver: 1,
    num: 2,
    reserved: [0; 2],
    offset: [
        offset_of!(ResourceTable, vdev) as u32,
        offset_of!(ResourceTable, trace) as u32,
    ],
    vdev: FwRscVdev {
        ty: RSC_VDEV,
        id: VIRTIO_ID_RPMSG,
        notifyid: 0,
        dfeatures: VIRTIO_RPMSG_F_NS,
        gfeatures: 0,
        config_len: 0,
        status: 0,
        num_of_vrings: 2,
        reserved: [0; 2],
        vring: [
            FwRscVdevVring {
                da: VRING_ADDR_ANY,
                align: VRING_ALIGN,
                num: VRING_NUM,
                notifyid: 1,
                pa: 0,
            },
            FwRscVdevVring {
                da: VRING_ADDR_ANY,
                align: VRING_ALIGN,
                num: VRING_NUM,
                notifyid: 2,
                pa: 0,
            },
        ],
    },
    trace: FwRscTrace {
        ty: RSC_TRACE,
        da: layout::TRACE_BUF_BASE,
        len: layout::TRACE_BUF_SIZE,
        reserved: 0,
        name: name32("trace:r5f0"),
    },
}));

fn table() -> *const ResourceTable {
    RESOURCE_TABLE.0.get()
}

/// Table version (also used to keep the table alive through the link).
pub fn version() -> u32 {
    // SAFETY: plain volatile read of the table.
    unsafe { read_volatile(addr_of!((*table()).ver)) }
}

/// virtio status byte written by Linux (`VIRTIO_CONFIG_S_DRIVER_OK` = 4 when ready).
pub fn vdev_status() -> u8 {
    // SAFETY: volatile read of a field Linux updates.
    unsafe { read_volatile(addr_of!((*table()).vdev.status)) }
}

/// (device address, number of buffers, alignment, notify id) of vring `i`, as filled in by Linux.
pub fn vring(i: usize) -> (u32, u32, u32, u32) {
    // SAFETY: volatile reads of fields Linux updates.
    unsafe {
        let v = addr_of!((*table()).vdev.vring[i]);
        (
            read_volatile(addr_of!((*v).da)),
            read_volatile(addr_of!((*v).num)),
            read_volatile(addr_of!((*v).align)),
            read_volatile(addr_of!((*v).notifyid)),
        )
    }
}
