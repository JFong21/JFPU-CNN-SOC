        #
        # interrupts and exceptions while in supervisor
        # mode come here.
        #
        # the current stack is a kernel stack.
        # push registers, call kerneltrap().
        # when kerneltrap() returns, restore registers, return.
        #
.globl kerneltrap
.globl kernelvec
.align 4
kernelvec:
        # make room to save registers.
        addi sp, sp, -128

        # save caller-saved registers.
        sw ra, 0(sp)
        sw sp, 4(sp)
        sw gp, 8(sp)
        sw tp, 12(sp)
        sw t0, 16(sp)
        sw t1, 20(sp)
        sw t2, 24(sp)
        sw a0, 36(sp)
        sw a1, 40(sp)
        sw a2, 44(sp)
        sw a3, 48(sp)
        sw a4, 52(sp)
        sw a5, 56(sp)
        sw a6, 60(sp)
        sw a7, 64(sp)
        sw t3, 108(sp)
        sw t4, 112(sp)
        sw t5, 116(sp)
        sw t6, 120(sp)

        # call the C trap handler in trap.c
        call kerneltrap

        # restore registers.
        lw ra, 0(sp)
        lw sp, 4(sp)
        lw gp, 8(sp)
        # not tp (contains hartid), in case we moved CPUs
        lw t0, 16(sp)
        lw t1, 20(sp)
        lw t2, 24(sp)
        lw a0, 36(sp)
        lw a1, 40(sp)
        lw a2, 44(sp)
        lw a3, 48(sp)
        lw a4, 52(sp)
        lw a5, 56(sp)
        lw a6, 60(sp)
        lw a7, 64(sp)
        lw t3, 108(sp)
        lw t4, 112(sp)
        lw t5, 116(sp)
        lw t6, 120(sp)

        addi sp, sp, 128

        # return to whatever we were doing in the kernel.
        sret

        #
        # machine-mode timer interrupt.
        #
        # rv32 (this SoC's port): mtimecmp is a 64-bit CLINT register reached as two
        # 32-bit words, so the add carries by hand, and the high word is written while the
        # low word holds all ones, so the compare can't match a half-written value.
        #
.globl timervec
.align 4
timervec:
        # start.c has set up the memory that mscratch points to:
        # scratch[0,4,8,12] : register save area.
        # scratch[16] : address of CLINT's MTIMECMP register.
        # scratch[20] : desired interval between interrupts.
        # scratch[24] : flag for devintr(): a timer tick happened.
        # scratch[28] : address of the Ethernet controller's CTRL register.
        # scratch[32] : CTRL with the controller's interrupts masked.
        # scratch[36] : flag for devintr(): the Ethernet controller interrupted.
        #
        # Two causes come here: the timer and the machine external interrupt,
        # which on this SoC is the Ethernet controller's line (nic.c). For
        # the external one, mask it at the controller (it is level-triggered
        # and would fire again at once), flag it, and let supervisor mode
        # deal with it like the tick.

        csrrw a0, mscratch, a0
        sw a1, 0(a0)
        sw a2, 4(a0)
        sw a3, 8(a0)
        sw a4, 12(a0)

        csrr a1, mcause
        li a2, 0x8000000b             # machine external interrupt
        bne a1, a2, 1f
        lw a1, 28(a0)
        lw a2, 32(a0)
        sw a2, 0(a1)                  # mask the controller's interrupt
        addi a3, a0, 36               # its flag
        j 2f
1:

        # schedule the next timer interrupt
        # by adding interval to mtimecmp.
        lw a1, 16(a0) # CLINT_MTIMECMP(hart)
        lw a2, 20(a0) # interval
        lw a3, 0(a1)  # low word
        lw a4, 4(a1)  # high word
        add a2, a3, a2
        sltu a3, a2, a3
        add a4, a4, a3
        li a3, -1
        sw a3, 0(a1)
        sw a4, 4(a1)
        sw a2, 0(a1)
        addi a3, a0, 24               # the tick's flag
2:
        # say why: one word per cause, set with a plain store. devintr() on
        # this hart reads a word and, if it is set, clears it before it acts,
        # so a cause that comes again in between is covered by that action
        # (or raises the software interrupt again). Only this hart touches its
        # words, so no atomic is needed. (An atomic swap from supervisor mode
        # on these words hung the two-hart SoC: see guide 45.5.) ...
        li a2, 1
        sw a2, 0(a3)

        # ... and arrange for a supervisor software interrupt
        # after this handler returns.
        li a1, 2
        csrs sip, a1

        lw a4, 12(a0)
        lw a3, 8(a0)
        lw a2, 4(a0)
        lw a1, 0(a0)
        csrrw a0, mscratch, a0

        mret
