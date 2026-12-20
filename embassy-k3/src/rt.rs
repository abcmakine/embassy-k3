// SPDX-License-Identifier: Apache-2.0
//! Start-up and exception handlers on top of `aarch32-rt`.
//!
//! `_start` (reset) runs from ATCM (section `.k3_boot`) with the MPU off. It disables caches and the
//! MPU, programs [`crate::mpu::__EMBASSY_K3_MPU_REGIONS`], enables the MPU and the L1 caches, and
//! continues with `aarch32-rt`'s `_default_start` (stacks, `.bss`, `.data`,
//! FPU, `kmain`).
//!
//! Linux requires a boot address aligned to 1 MiB, so the ELF entry point must
//! be the vector table at ATCM address 0 (`--entry=_vector_table`).

use aarch32_rt as _;

core::arch::global_asm!(
    r#"
    .pushsection .k3_boot,"ax",%progbits
    .arm
    .global _start
    .type _start, %function
    .p2align 2
_start:
    /* Boot progress markers in the trace buffer ("1" entry, "2" MPU on);
       overwritten once `trace::init` runs. Visible in trace0 if start-up hangs. */
    ldr     r10, ={trace}
    mov     r11, #'1'
    strb    r11, [r10]
    mov     r11, #0
    strb    r11, [r10, #1]
    /* SCTLR: MPU (M), D-cache (C), I-cache (I) off, low vectors (V=0), VIC port off (VE=0). */
    mrc     p15, 0, r0, c1, c0, 0
    bic     r0, r0, #0x1
    bic     r0, r0, #0x4
    bic     r0, r0, #0x1000
    bic     r0, r0, #0x2000
    bic     r0, r0, #0x1000000
    dsb
    mcr     p15, 0, r0, c1, c0, 0
    isb

    /* Disable every MPU region (a previous firmware may have left some). */
    mrc     p15, 0, r1, c0, c0, 4       /* MPUIR */
    ubfx    r1, r1, #8, #8              /* DREGION: number of data regions */
    mov     r2, #0
    mov     r3, #0
1:  cmp     r2, r1
    bhs     2f
    mcr     p15, 0, r2, c6, c2, 0       /* RGNR */
    mcr     p15, 0, r3, c6, c1, 2       /* DRSR = 0 */
    add     r2, r2, #1
    b       1b
2:
    ldr     r4, =__EMBASSY_K3_MPU_REGIONS
    ldr     r5, =__EMBASSY_K3_MPU_REGION_COUNT
    ldr     r5, [r5]
    mov     r2, #0
3:  cmp     r2, r5
    bhs     4f
    ldm     r4!, {{r6, r7, r8}}         /* base, size_enable, access */
    mcr     p15, 0, r2, c6, c2, 0       /* RGNR */
    mcr     p15, 0, r6, c6, c1, 0       /* DRBAR */
    mcr     p15, 0, r8, c6, c1, 4       /* DRACR */
    mcr     p15, 0, r7, c6, c1, 2       /* DRSR */
    add     r2, r2, #1
    b       3b
4:
    mrc     p15, 0, r0, c1, c0, 0
    orr     r0, r0, #0x1
    dsb
    mcr     p15, 0, r0, c1, c0, 0
    isb
    mov     r11, #'2'
    strb    r11, [r10, #1]
    mov     r11, #0
    strb    r11, [r10, #2]

    /* Invalidate both L1 caches, then enable them (SCTLR.C, SCTLR.I). */
    mov     r0, #0
    mcr     p15, 0, r0, c15, c5, 0      /* R5: invalidate entire data cache */
    mcr     p15, 0, r0, c7, c5, 0       /* ICIALLU */
    dsb
    mrc     p15, 0, r0, c1, c0, 0
    orr     r0, r0, #0x4
    orr     r0, r0, #0x1000
    dsb
    mcr     p15, 0, r0, c1, c0, 0
    isb
    ldr     pc, =_default_start
    .ltorg
    .size _start, . - _start
    .popsection
    "#,
    trace = const crate::layout::TRACE_BUF_BASE,
);

// FIQ entry. FIQ mode banks r8-r12, sp and lr; save the AAPCS caller-saved
// core and VFP registers, call into Rust, and return to the interrupted code.
core::arch::global_asm!(
    r#"
    .pushsection .text._asm_fiq_handler,"ax",%progbits
    .arm
    .fpu vfpv3-d16
    .global _asm_fiq_handler
    .type _asm_fiq_handler, %function
    .p2align 2
_asm_fiq_handler:
    sub     lr, lr, #4
    push    {{r0-r3, r12, lr}}
    vpush   {{d0-d7}}
    vmrs    r0, fpscr
    push    {{r0, r1}}
    bl      _embassy_k3_fiq
    pop     {{r0, r1}}
    vmsr    fpscr, r0
    vpop    {{d0-d7}}
    ldm     sp!, {{r0-r3, r12, pc}}^
    .size _asm_fiq_handler, . - _asm_fiq_handler
    .popsection
    "#
);

#[unsafe(no_mangle)]
extern "C" fn _embassy_k3_fiq() {
    crate::vim::on_fiq();
}

#[unsafe(no_mangle)]
extern "C" fn _irq_handler() {
    crate::vim::on_irq();
}

fn fault(kind: &str, addr: usize, far: u32, fsr: u32) -> ! {
    crate::println!("\n*** {kind} at pc={addr:#010x} far={far:#010x} fsr={fsr:#010x}");
    // Keep answering the mailbox so Linux can still stop the core.
    loop {
        crate::remoteproc::poll();
    }
}

#[unsafe(no_mangle)]
extern "C" fn _data_abort_handler(addr: usize) -> ! {
    let far = aarch32_cpu::register::Dfar::read().0;
    let fsr = aarch32_cpu::register::Dfsr::read().raw_value();
    fault("data abort", addr, far, fsr)
}

#[unsafe(no_mangle)]
extern "C" fn _prefetch_abort_handler(addr: usize) -> ! {
    let far = aarch32_cpu::register::Ifar::read().0;
    let fsr = aarch32_cpu::register::Ifsr::read().raw_value();
    fault("prefetch abort", addr, far, fsr)
}

#[unsafe(no_mangle)]
extern "C" fn _undefined_handler(addr: usize) -> ! {
    fault("undefined instruction", addr, 0, 0)
}
