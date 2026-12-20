// SPDX-License-Identifier: Apache-2.0
//! SoC constants for the selected core.
//!
//! Sources: TI MCU+ SDK for K3 (`mcupsdk-core-k3`, branch `k3_main`):
//! - `source/drivers/hw_include/j722s/cslr_soc_baseaddress.h`
//! - `source/drivers/hw_include/j722s/cslr_intr_r5fss0_core0.h`
//! - `source/kernel/.meta/dpl/hwi_j722s.syscfg.js` (VIM base)
//! - `source/kernel/.meta/dpl/timer_j722s.syscfg.js` (DMTimer clocks / IRQs)

/// VIM (Vectored Interrupt Manager), core-private address.
pub const VIM_BASE: usize = 0x2FFF_0000;

/// Number of interrupt lines handled by the VIM.
pub const VIM_NUM_IRQS: usize = 512;

/// WKUP_GTC0 CFG1 region: CNTCR / CNTSR / CNTCV / CNTFID0.
pub const GTC_CFG1_BASE: usize = 0x00A9_0000;

/// GTC frequency as configured by the boot firmware (Linux `arch_timer` reports 200 MHz).
pub const GTC_HZ: u64 = 200_000_000;

/// MAIN domain DMTimer 0..7 base addresses.
pub const DMTIMER_BASE: [usize; 8] = [
    0x0240_0000,
    0x0241_0000,
    0x0242_0000,
    0x0243_0000,
    0x0244_0000,
    0x0245_0000,
    0x0246_0000,
    0x0247_0000,
];

/// VIM interrupt line of MAIN DMTimer 0..7 on R5FSS0_CORE0
/// (`CSLR_R5FSS0_CORE0_INTR_TIMERn_INTR_PEND_0`).
pub const DMTIMER_IRQ: [u16; 8] = [24, 25, 26, 27, 28, 29, 34, 35];

/// DMTimer functional clock after reset (clock mux 0 = HFOSC0, 25 MHz crystal).
pub const DMTIMER_HZ: u64 = 25_000_000;

/// MAIN domain UART 0..6 base addresses.
pub const UART_BASE: [usize; 7] = [
    0x0280_0000,
    0x0281_0000,
    0x0282_0000,
    0x0283_0000,
    0x0284_0000,
    0x0285_0000,
    0x0286_0000,
];

/// VIM interrupt line of MAIN UART 0..6 (`CSLR_R5FSS0_CORE0_INTR_UARTn_USART_IRQ_0`).
pub const UART_IRQ: [u16; 7] = [210, 211, 212, 213, 214, 215, 216];

/// Mailbox cluster 0..7 base addresses.
pub const MAILBOX_BASE: [usize; 8] = [
    0x2900_0000,
    0x2901_0000,
    0x2902_0000,
    0x2903_0000,
    0x2904_0000,
    0x2905_0000,
    0x2906_0000,
    0x2907_0000,
];

/// Linux (A53SS0_0) -> this core: (cluster base, FIFO, mailbox user of this core).
/// From the board DT (`mbox-main-r5-0`: `ti,mbox-tx = <1 0 0>`) and MCU+ SDK
/// `ipc_notify_v0_cfg.c` (MAIN R5F receives as user 3 of cluster 3).
pub const LINUX_MBOX_RX: (usize, u8, u8) = (MAILBOX_BASE[3], 1, 3);
/// This core -> Linux (`ti,mbox-rx = <0 0 0>`; Linux receives as user 0).
pub const LINUX_MBOX_TX: (usize, u8, u8) = (MAILBOX_BASE[3], 0, 0);
/// VIM line for `LINUX_MBOX_RX` (`..._MAILBOX_CLUSTER_3_MAILBOX_CLUSTER_PEND_3`).
pub const LINUX_MBOX_IRQ: u16 = 116;
