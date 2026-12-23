// Register test tasks: the classic way to prove a new FreeRTOS port saves and restores every
// register (the kernel's own demos do the same).
//
// Each task loads a known value into every register it may touch (x1 and x5..x30; sp, gp and
// tp are left alone) and then checks them forever. A context switch that lost or swapped any
// register, in any of the ways a switch can happen, shows up as a mismatch:
//   regtest_yield    yields (ecall) after every pass: the synchronous switch path
//   regtest_preempt  never yields or blocks: it only stops when an interrupt (the tick, the
//                    UART) takes the CPU in the middle of its checks, with every register live.
//                    It also checks that it always runs with interrupts on (mstatus.MIE)
// regtest_yield also yields with interrupts off every other pass (mstatus is per task)
// x31 is the scratch register: it holds each expected value in turn.
//
// a0 = a regtest_t (fw/rtos.c): +0 passes (incremented after every full check), +4 errors.
// On a mismatch the task counts the error and suspends itself.

.macro REGTEST name, base, yield
    .section .text.\name, "ax"
    .globl \name
    .align 2
\name:
    addi    sp, sp, -16
    sw      a0, 0(sp)                   // the regtest_t, kept on this task's own stack

    li      x1,  \base + 1
    li      x5,  \base + 5
    li      x6,  \base + 6
    li      x7,  \base + 7
    li      x8,  \base + 8
    li      x9,  \base + 9
    li      x10, \base + 10
    li      x11, \base + 11
    li      x12, \base + 12
    li      x13, \base + 13
    li      x14, \base + 14
    li      x15, \base + 15
    li      x16, \base + 16
    li      x17, \base + 17
    li      x18, \base + 18
    li      x19, \base + 19
    li      x20, \base + 20
    li      x21, \base + 21
    li      x22, \base + 22
    li      x23, \base + 23
    li      x24, \base + 24
    li      x25, \base + 25
    li      x26, \base + 26
    li      x27, \base + 27
    li      x28, \base + 28
    li      x29, \base + 29
    li      x30, \base + 30

1:  // check every register
    .irp    r, 1,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30
    li      x31, \base + \r
    bne     x\r, x31, 9f
    .endr

    // mstatus is part of each task's context too. Outside a critical section a task always
    // runs with interrupts on (MIE); a port that handed this task another task's mstatus
    // could leave them off, and a task like this one, which never calls the kernel, would
    // then keep the CPU for good
    .if !\yield
    csrr    x31, mstatus
    andi    x31, x31, 8
    beqz    x31, 9f
    .endif

    // passes++ (x30 borrowed, put back below)
    lw      x31, 0(sp)
    lw      x30, 0(x31)
    addi    x30, x30, 1
    sw      x30, 0(x31)
    .if \yield
    // every other pass yields with interrupts off, as the kernel does when it yields inside
    // a critical section: the task switched to must still get its own mstatus (MIE on), and
    // this task must come back with MIE still off
    andi    x30, x30, 1
    li      x31, \base + 30
    beqz    x30, 2f
    li      x30, \base + 30
    csrci   mstatus, 8
    ecall                               // portYIELD(): the port's trap handler switches tasks
    csrr    x31, mstatus
    andi    x31, x31, 8
    csrsi   mstatus, 8
    bnez    x31, 9f
    j       1b
2:  mv      x30, x31
    ecall
    .else
    li      x30, \base + 30
    .endif
    j       1b

9:  // a register changed under us
    lw      x31, 0(sp)
    lw      x30, 4(x31)
    addi    x30, x30, 1
    sw      x30, 4(x31)
    li      a0, 0
    call    vTaskSuspend                // suspend ourselves; the monitor reports it
    j       .
.endm

    REGTEST regtest_yield,   0x5A000000, 1
    REGTEST regtest_preempt, 0x3C000000, 0
