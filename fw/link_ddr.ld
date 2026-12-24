/* A program that runs from DDR2 through the CPU's caches (guide 37). It links at 0x8010_0000,
 * which is DDR2 byte 0x10_0000 (1 MB in: the detector's weights, WMEM, sit below it), and
 * everything is there: code, constants, data, .bss and the stack. The on-chip memories at 0 hold
 * only the boot loader (fw/ddrboot.c), which checks the image header below and jumps to _start.
 *
 * The image starts with a 16-byte header: magic "JFPU", the image's length in bytes, its entry
 * point, and a checksum of everything after the header (fw/mkddrimg.py fills that in after the
 * link). 3 MB is room enough for the simulation's DDR2 model (4 MB); the board has 128 MB.
 */

OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY {
    DDR (rwx) : ORIGIN = 0x80100000, LENGTH = 3M
}

_stack_top = ORIGIN(DDR) + LENGTH(DDR) - 16;

SECTIONS {
    .text : ALIGN(16) {
        _image_start = .;
        LONG(0x5550464A)                 /* "JFPU" */
        LONG(_image_end - _image_start)
        LONG(_start)
        LONG(0)                          /* checksum, fw/mkddrimg.py */
        KEEP(*(.text.init))
        *(.text .text.*)
    } > DDR
    _etext = .;

    .rodata : ALIGN(4) {
        *(.rodata .rodata.*)
        *(.srodata .srodata.*)
    } > DDR

    .data : ALIGN(4) {
        PROVIDE(__global_pointer$ = . + 0x800);
        *(.data .data.*)
        *(.sdata .sdata.*)
        . = ALIGN(16);
    } > DDR
    _image_end = .;

    .bss (NOLOAD) : ALIGN(4) {
        _bss_start = .;
        *(.bss .bss.*)
        *(.sbss .sbss.*)
        *(COMMON)
        . = ALIGN(4);
        _bss_end = .;
    } > DDR

    _end = .;

    /DISCARD/ : { *(.comment) *(.note*) *(.riscv.attributes) *(.eh_frame*) }
}

ASSERT(_end <= _stack_top - 4096, "image runs into the stack")
