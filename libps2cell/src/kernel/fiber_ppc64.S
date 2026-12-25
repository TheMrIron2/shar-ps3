/* Full 64-bit PowerPC64 ELFv1 cooperative fiber switcher for libps2cell.
 * Works on both Cell PPU (PS3 PSL1GHT) and big-endian PPC64 Linux (QEMU host tests).
 *
 * Signature:
 *   void ps2cell_fiber_switch(uint32_t *old_sp, uint32_t *old_pc,
 *                             uint32_t new_sp, uint32_t new_pc);
 *
 * ABI notes:
 *   - Saves all 64-bit non-volatile GPRs (r14-r31), TOC (r2), CR, and LR on the
 *     current fiber stack so LP64 values in r14-r31 are NEVER truncated.
 *   - On ELFv1 PPC64, a C function pointer (initial FiberEntry) points to an OPD
 *     function descriptor {code_addr, toc_addr}. A saved resume point inside this
 *     routine sets bit 0 (resume_label | 1) so we distinguish direct resume vs OPD entry!
 */

#define FRAME_SIZE 256

    .section ".opd","aw"
    .align 3
    .globl ps2cell_fiber_switch
ps2cell_fiber_switch:
    .quad .L.ps2cell_fiber_switch, .TOC.@tocbase, 0

    .text
    .align 2
.L.ps2cell_fiber_switch:
    mflr    %r0
    mfcr    %r12
    std     %r0,  16(%r1)
    stdu    %r1, -FRAME_SIZE(%r1)

    /* Save TOC, CR, and all callee-saved 64-bit GPRs r14..r31 */
    std     %r2,   40(%r1)
    std     %r12,  48(%r1)
    std     %r14,  64(%r1)
    std     %r15,  72(%r1)
    std     %r16,  80(%r1)
    std     %r17,  88(%r1)
    std     %r18,  96(%r1)
    std     %r19, 104(%r1)
    std     %r20, 112(%r1)
    std     %r21, 120(%r1)
    std     %r22, 128(%r1)
    std     %r23, 136(%r1)
    std     %r24, 144(%r1)
    std     %r25, 152(%r1)
    std     %r26, 160(%r1)
    std     %r27, 168(%r1)
    std     %r28, 176(%r1)
    std     %r29, 184(%r1)
    std     %r30, 192(%r1)
    std     %r31, 200(%r1)

    /* Store current stack pointer into *old_sp (32-bit EA on PS3 LV2 < 4 GiB) */
    stw     %r1, 0(%r3)

    /* Compute resume address with bit 0 set (marks direct resume, not ELFv1 OPD) */
    bl      .L.get_pc
.L.get_pc:
    mflr    %r11
    addi    %r11, %r11, (.L.resume - .L.get_pc)
    ori     %r11, %r11, 1
    stw     %r11, 0(%r4)

    /* Switch stack to new_sp (zero-extended 32-bit, aligned down to 16 bytes) */
    clrldi  %r5, %r5, 32
    rldicr  %r1, %r5, 0, 59

    /* Inspect new_pc: bit 0 == 1 -> direct resume; bit 0 == 0 -> ELFv1 OPD entry */
    clrldi  %r6, %r6, 32
    andi.   %r0, %r6, 1
    bne     .L.jump_resume

    /* Brand-new fiber entry via ELFv1 OPD descriptor: reserve valid 112-byte min frame */
    li      %r0, 0
    stdu    %r0, -112(%r1)
    ld      %r0, 0(%r6)
    ld      %r2, 8(%r6)
    mtctr   %r0
    bctr

.L.jump_resume:
    rldicr  %r6, %r6, 0, 62    /* Clear bit 0 */
    mtctr   %r6
    bctr

.L.resume:
    ld      %r14,  64(%r1)
    ld      %r15,  72(%r1)
    ld      %r16,  80(%r1)
    ld      %r17,  88(%r1)
    ld      %r18,  96(%r1)
    ld      %r19, 104(%r1)
    ld      %r20, 112(%r1)
    ld      %r21, 120(%r1)
    ld      %r22, 128(%r1)
    ld      %r23, 136(%r1)
    ld      %r24, 144(%r1)
    ld      %r25, 152(%r1)
    ld      %r26, 160(%r1)
    ld      %r27, 168(%r1)
    ld      %r28, 176(%r1)
    ld      %r29, 184(%r1)
    ld      %r30, 192(%r1)
    ld      %r31, 200(%r1)
    ld      %r12,  48(%r1)
    ld      %r2,   40(%r1)
    addi    %r1, %r1, FRAME_SIZE
    ld      %r0,  16(%r1)
    mtcr    %r12
    mtlr    %r0
    blr
