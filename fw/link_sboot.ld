/* The secure boot ROM (fw/sboot.c, guide 49): link.ld's layout, 16 KB, with one rule added.
 *
 * The code runs from the instruction memory, which nothing but the debugger can write (and the
 * SECURE build keeps the debugger off until a signed image allows it). Constants and variables
 * live in the data memory, which every program can write, and the FPGA's block RAM keeps what a
 * program left there across a reset. So a booted program could change the ROM's constants before
 * the next reset: its idea of a good signature, say. The ROM therefore has none there: the link
 * fails if anything but printed text lands in .rodata or .data (fw/Makefile builds it with
 * -fno-jump-tables -fno-tree-switch-conversion, so switches don't become tables). Its .bss is
 * cleared by crt0 at every start, and the stack is written before it is read.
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

    /* printed text only: changing it changes what the ROM says, not what it decides */
    .rodata.text : ALIGN(4) {
        *(.rodata.str1.* .rodata.*.str1.*)     /* GCC's string sections (C names have no dots) */
        *(.srodata.str1.* .srodata.*.str1.*)
    } > RAM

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

ASSERT(SIZEOF(.rodata) == 0, "sboot: constant data in the writable data memory (a table?): the ROM must not trust it")
ASSERT(SIZEOF(.data) == 0, "sboot: an initialised variable in the writable data memory: the ROM must not trust it")
ASSERT(_etext <= ORIGIN(RAM) + LENGTH(RAM), "text overflows instruction memory")
ASSERT(_end <= _stack_top - (DEFINED(STACK_MIN) ? STACK_MIN : 256), "image runs into the stack")
