        # the SoC's boot loader (fw/ddrboot.c) checks the image header at
        # 0x80100000 (kernel.ld) and jumps here in machine mode.
        # (rv32 port: qemu -kernel loaded xv6-riscv at 0x80000000.)
.section .text.entry
.global _entry
_entry:
        # .bss isn't part of the image: hart 0 clears it. (qemu's loader did.)
        # On the two-hart SoC (guide 42) the boot loader keeps hart 1 parked
        # until hart 0 writes hart 1's msip, which hart 0 does once .bss is
        # clear, so nothing hart 1 writes is wiped. hart 1 skips to its stack.
        csrr t0, mhartid
        bnez t0, 2f
        la t0, _bss_start
        la t1, _bss_end
1:
        bgeu t0, t1, 3f
        sw zero, 0(t0)
        addi t0, t0, 4
        j 1b
3:
        fence w, w
        li t0, 0x1F000004       # CLINT msip[1]: let hart 1 go (one hart: ignored)
        li t1, 1
        sw t1, 0(t0)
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
