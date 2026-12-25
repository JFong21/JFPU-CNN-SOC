        # the SoC's boot loader (fw/ddrboot.c) checks the image header at
        # 0x80100000 (kernel.ld) and jumps here in machine mode.
        # (rv32 port: qemu -kernel loaded xv6-riscv at 0x80000000.)
.section .text.entry
.global _entry
_entry:
        # .bss isn't part of the image: clear it. (qemu's loader did.)
        la t0, _bss_start
        la t1, _bss_end
1:
        bgeu t0, t1, 2f
        sw zero, 0(t0)
        addi t0, t0, 4
        j 1b
2:
        # set up a stack for C.
        # stack0 is declared in start.c,
        # with a 4096-byte stack per CPU.
        # sp = stack0 + (hartid * 4096)
        la sp, stack0
        li a0, 1024*4
        csrr a1, mhartid
        addi a1, a1, 1
        mul a0, a0, a1
        add sp, sp, a0
        # jump to start() in start.c
        call start
spin:
        j spin
