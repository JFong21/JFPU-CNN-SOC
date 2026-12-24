// The data fw/ddrmnist.c works on, pulled into its DDR2 image from the same files the
// accelerator's memories load (fw/Makefile turns mem/*.hex into build/*.bin first)
    .section .rodata.ddr_data, "a"
    .balign 16
    .globl ddr_weights
ddr_weights:
    .incbin "build/ddr_weights.bin"
    .balign 16
    .globl ddr_bias
ddr_bias:
    .incbin "build/ddr_bias.bin"
    .balign 16
    .globl ddr_images
ddr_images:
    .incbin "build/ddr_images.bin"
