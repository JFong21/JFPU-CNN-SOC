/* 64K: fw/rtos_f (FreeRTOS on the F build plus the FP register tasks, guide 43), which no
 * longer fits 32K; its SoC model has MEM_WORDS = 16384. Otherwise link32.ld.
 * Flat image for rv32i_core. Text goes in instruction memory, everything else is read
 * and written through data memory, and the same .hex normally loads into both.
 *
 * LENGTH below has to match the core's memories: IMEM_WORDS/DMEM_WORDS * 4 bytes.
 * 32K: the detector board top (MEM_WORDS = 8192), for fw/sar.c, which outgrew 16K when the
 * voice detector came in (the drone payload; board/nexys_a7_det_top.sv), and for fw/detect.c,
 * which outgrew it with the DDR2 weight commands (guide 22).
 * MMIO lives outside this region (IO_BASE), so it needs no space here.
 */

OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY {
    RAM (rwx) : ORIGIN = 0x00000000, LENGTH = 64K
}

_stack_top = ORIGIN(RAM) + LENGTH(RAM) - 16;

SECTIONS {
    .text : ALIGN(4) {
        KEEP(*(.text.init))
        *(.text .text.*)
    } > RAM
    _etext = .;

    .rodata : ALIGN(4) {
        *(.rodata .rodata.*)
        *(.srodata .srodata.*)
    } > RAM

    .data : ALIGN(4) {
        PROVIDE(__global_pointer$ = . + 0x800);
        *(.data .data.*)
        *(.sdata .sdata.*)
    } > RAM

    .bss (NOLOAD) : ALIGN(4) {
        _bss_start = .;
        *(.bss .bss.*)
        *(.sbss .sbss.*)
        *(COMMON)
        . = ALIGN(4);
        _bss_end = .;
    } > RAM

    _end = .;

    /DISCARD/ : { *(.comment) *(.note*) *(.riscv.attributes) *(.eh_frame*) }
}

/* leave the top 256 bytes for the stack to grow down into (a program can ask for more:
   -Wl,--defsym=STACK_MIN=n, fw/Makefile) */
ASSERT(_etext <= ORIGIN(RAM) + LENGTH(RAM), "text overflows instruction memory")
ASSERT(_end <= _stack_top - (DEFINED(STACK_MIN) ? STACK_MIN : 256), "image runs into the stack")
