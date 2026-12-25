// startup for a two-hart program in DDR2 (fw/smptest.c, guide 42). Both harts come here from
// fw/ddrboot.c: hart 0 first, hart 1 once hart 0 writes its msip (smptest's main does, after .bss
// is clear). Each hart gets its own 8 KB stack below _stack_top, and main(hartid).

    .section .text.init, "ax"
    .globl _start
_start:
.option push
.option norelax
    la      gp, __global_pointer$
.option pop
    csrr    a0, mhartid
    la      sp, _stack_top
    slli    t0, a0, 13
    sub     sp, sp, t0
    bnez    a0, 2f

    la      t0, _bss_start
    la      t1, _bss_end
1:  bgeu    t0, t1, 2f
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       1b

2:  call    main
3:  j       3b
