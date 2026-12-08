//! MPU (PMSAv7) region table applied by the start-up code.
//!
//! The R5F comes out of reset with the MPU off, where data accesses are
//! Strongly-ordered and unaligned accesses fault. The start-up code
//! (`rt.rs`) programs this table before `.bss`/`.data` are initialised.
//!
//! Higher region numbers take priority where regions overlap.

use crate::layout;

/// One MPU region in register format.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Region {
    /// DRBAR: base address, aligned to the region size.
    pub base: u32,
    /// DRSR: `(log2(size) - 1) << 1 | enable`.
    pub size_enable: u32,
    /// DRACR: XN, AP, TEX, S, C, B.
    pub access: u32,
}

/// DRSR value for a power-of-two region size.
pub const fn size_enable(size: u32) -> u32 {
    assert!(size.is_power_of_two() && size >= 32);
    ((size.trailing_zeros() - 1) << 1) | 1
}

const XN: u32 = 1 << 12;
const AP_FULL: u32 = 0b011 << 8;
const S: u32 = 1 << 2;
const B: u32 = 1 << 0;
const TEX_1: u32 = 0b001 << 3;

/// Shareable device memory, never executable.
pub const DEVICE: u32 = XN | AP_FULL | S | B;
/// Normal memory, non-cacheable.
pub const NORMAL_NC: u32 = AP_FULL | TEX_1;
/// Normal memory, write-back write-allocate, non-shareable
/// (on the R5, shareable Normal memory is never cached).
pub const NORMAL_WB: u32 = AP_FULL | TEX_1 | C | B;
const C: u32 = 1 << 1;

/// 16 MiB window holding this core's DMA region and carve-out (cacheable).
const DDR_WINDOW: u32 = layout::DMA_BASE & !(0x100_0000 - 1);
/// Non-cacheable window at the start of the carve-out: resource table + trace buffer.
const SHARED_SIZE: u32 = (layout::TRACE_BUF_BASE + layout::TRACE_BUF_SIZE - layout::RSC_TABLE_BASE).next_power_of_two();

/// Regions for the AM67A MAIN R5F.
///
/// - Code, data and stacks in the carve-out are cached (write-back).
/// - Everything Linux also touches stays non-cacheable: the resource table and
///   trace buffer, the DMA/vring region, IPC memory elsewhere in `0xA...`.
#[unsafe(no_mangle)]
pub static __EMBASSY_K3_MPU_REGIONS: [Region; 7] = [
    // Background: whole 4 GiB as device memory (peripherals), no execution.
    Region {
        base: 0,
        size_enable: 0x3F,
        access: DEVICE,
    },
    Region {
        base: layout::ATCM_BASE,
        size_enable: size_enable(layout::ATCM_SIZE),
        access: NORMAL_NC,
    },
    Region {
        base: layout::BTCM_BASE,
        size_enable: size_enable(layout::BTCM_SIZE),
        access: NORMAL_NC,
    },
    // 0xA000_0000 - 0xAFFF_FFFF: remote-core carve-outs and IPC shared memory.
    Region {
        base: 0xA000_0000,
        size_enable: size_enable(0x1000_0000),
        access: NORMAL_NC,
    },
    Region {
        base: DDR_WINDOW,
        size_enable: size_enable(0x100_0000),
        access: NORMAL_WB,
    },
    Region {
        base: layout::DMA_BASE,
        size_enable: size_enable(layout::DMA_SIZE),
        access: NORMAL_NC,
    },
    Region {
        base: layout::RSC_TABLE_BASE,
        size_enable: size_enable(SHARED_SIZE),
        access: NORMAL_NC,
    },
];

/// Number of entries in [`__EMBASSY_K3_MPU_REGIONS`].
#[unsafe(no_mangle)]
pub static __EMBASSY_K3_MPU_REGION_COUNT: u32 = __EMBASSY_K3_MPU_REGIONS.len() as u32;

const _: () = assert!(layout::DDR_BASE >= 0xA000_0000 && layout::DDR_BASE + layout::DDR_SIZE <= 0xB000_0000);
const _: () = assert!(layout::DDR_BASE >= DDR_WINDOW && layout::DDR_BASE + layout::DDR_SIZE <= DDR_WINDOW + 0x100_0000);
const _: () = assert!(layout::DMA_BASE.is_multiple_of(layout::DMA_SIZE) && layout::DMA_SIZE.is_power_of_two());
const _: () = assert!(layout::RSC_TABLE_BASE.is_multiple_of(SHARED_SIZE));
const _: () = assert!(layout::RSC_TABLE_BASE + SHARED_SIZE <= layout::DDR_BASE + layout::DDR_SIZE);
