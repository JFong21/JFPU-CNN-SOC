/* Flat image for rv32i_core. Text goes in instruction memory, everything else is read
 * and written through data memory, and the same .hex normally loads into both.
 *
 * LENGTH below has to match the core's memories: IMEM_WORDS/DMEM_WORDS * 4 bytes.
 * 16K = a tile's DMEM_WORDS of 4096 (manycore/rtl/mc_tile.sv). Change this one number and the stack follows.
 * The instruction memory is only 8K (IMEM_WORDS 2048): everything loaded (code, constants, initial
 * data) has to fit in it, checked at the bottom.
 * MMIO lives outside this region (IO_BASE), so it needs no space here.
 */

OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY {
    RAM (rwx) : ORIGIN = 0x00000000, LENGTH = 16K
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
ASSERT(_bss_start <= ORIGIN(RAM) + 8K, "the loaded image overflows the 8 KiB instruction memory")
ASSERT(_end <= _stack_top - (DEFINED(STACK_MIN) ? STACK_MIN : 256), "image runs into the stack")
