OUTPUT_ARCH( "riscv" )
ENTRY( _entry )

/*
 * rv32 port for JFPU-CNN-SOC: the kernel is a DDR2 program image for the
 * SoC's boot loader (fw/ddrboot.c, fw/link_ddr.ld): it links at
 * 0x8010_0000 and starts with the image header (magic "JFPU", the image's
 * length, the entry point, and a checksum that fw/mkddrimg.py fills in).
 * The image is everything up to the end of .data, including the file
 * system (fsimg.S); .bss isn't in it, entry.S clears it.
 */

SECTIONS
{
  . = 0x80100000;

  .text : {
    _image_start = .;
    LONG(0x5550464A)
    LONG(_image_end - _image_start)
    LONG(_entry)
    LONG(0)
    KEEP(*(.text.entry))
    *(.text .text.*)
    . = ALIGN(0x1000);
    _trampoline = .;
    *(trampsec)
    . = ALIGN(0x1000);
    ASSERT(. - _trampoline == 0x1000, "error: trampoline larger than one page");
    PROVIDE(etext = .);
  }

  .rodata : {
    . = ALIGN(16);
    *(.srodata .srodata.*) /* do not need to distinguish this from .rodata */
    . = ALIGN(16);
    *(.rodata .rodata.*)
  }

  .data : {
    . = ALIGN(16);
    *(.sdata .sdata.*) /* do not need to distinguish this from .data */
    . = ALIGN(16);
    *(.data .data.*)
    . = ALIGN(16);
    _image_end = .;
  }

  .bss : {
    . = ALIGN(16);
    _bss_start = .;
    *(.sbss .sbss.*) /* do not need to distinguish this from .bss */
    . = ALIGN(16);
    *(.bss .bss.*)
    . = ALIGN(16);
    _bss_end = .;
  }

  PROVIDE(end = .);

  /DISCARD/ : { *(.riscv.attributes) *(.comment) *(.note*) *(.eh_frame*) }
}
