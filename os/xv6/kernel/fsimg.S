# the file system image, in the kernel's data (ramdisk.c). The Makefile
# builds fs.img before the kernel.
        .section .data
        .balign 4096
        .globl fsimg_start, fsimg_end
fsimg_start:
        .incbin "fs.img"
fsimg_end:
