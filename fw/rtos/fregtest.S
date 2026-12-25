// Floating-point register test tasks (rtos_f: FreeRTOS with configENABLE_FPU, guide 43): the
// FP counterpart of regtest.S. The port saves f0-f31 and fcsr on a task's stack when it
// switches away from a task whose mstatus.FS is Dirty, and restores them (FS Clean) when the
// task comes back; a task that never touched the FPU keeps FS Clean and costs nothing.
//
// Each task fills f0-f31 with its own values (fmv.w.x, which makes FS Dirty), sets its own
// rounding mode and flags (frm, fflags), then checks all of them forever:
//   fregtest_yield    yields (ecall) after every pass
//   fregtest_preempt  never yields: only the tick and the UART interrupt take it away, in the
//                     middle of a check with every f register live
// Both run at the same priority as regtest_yield/preempt and the other busy tasks, so the
// switches between them go through tasks with FS Clean and tasks with FS Dirty.
// It also does real arithmetic with its own rounding mode each pass (1/3 rounded down or up:
// another task's frm would give the other answer).
//
// a0 = an fregtest_t (fw/rtos.c): +0 passes, +4 errors, +8/+12 the value read and the value
// expected at the first mismatch, after which the task suspends itself. x30/x31 are scratch.

.macro FREGTEST name, base, frm, flags, yield
    .section .text.\name, "ax"
    .globl \name
    .align 2
\name:
    addi    sp, sp, -16
    sw      a0, 0(sp)
    li      x31, \frm
    csrw    frm, x31
    .irp    r, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29
    li      x31, \base + \r * 0x10101
    fmv.w.x f\r, x31
    .endr
    li      x31, 0x3f800000             // f30 = 1.0, f31 = 3.0: 1/3 below
    fmv.w.x f30, x31
    li      x31, 0x40400000
    fmv.w.x f31, x31

1:  li      x31, \flags
    csrw    fflags, x31
    .irp    r, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29
    li      x31, \base + \r * 0x10101
    fmv.x.w x30, f\r
    bne     x30, x31, 9f
    .endr
    // 1/3 with this task's dynamic rounding mode: 0x3eaaaaaa rounding down (frm 2),
    // 0x3eaaaaab rounding up (frm 3). It raises NX, so fflags must now be \flags | NX
    fdiv.s  f29, f30, f31
    fmv.x.w x30, f29
    li      x31, 0x3eaaaaaa + (\frm - 2)   // frm is 2 or 3 here
    bne     x30, x31, 9f
    csrr    x30, fflags
    li      x31, \flags | 1
    bne     x30, x31, 9f
    li      x31, \base + 29 * 0x10101   // put f29 back
    fmv.w.x f29, x31
    csrr    x30, frm
    li      x31, \frm
    bne     x30, x31, 9f

    lw      x31, 0(sp)                  // passes++
    lw      x30, 0(x31)
    addi    x30, x30, 1
    sw      x30, 0(x31)
    .if \yield
    ecall
    .endif
    j       1b

9:  sw      x30, 12(sp)                 // what was read, and what was expected
    sw      x31, 8(sp)
    lw      x31, 0(sp)
    lw      x30, 12(sp)
    sw      x30, 8(x31)                 // +8 read, +12 expected (identifies the check)
    lw      x30, 8(sp)
    sw      x30, 12(x31)
    lw      x30, 4(x31)                 // errors++, then suspend
    addi    x30, x30, 1
    sw      x30, 4(x31)
    li      a0, 0
    call    vTaskSuspend
    j       .
.endm

    FREGTEST fregtest_yield,   0x41000000, 2, 0x10, 1
    FREGTEST fregtest_preempt, 0xc2000000, 3, 0x04, 0
