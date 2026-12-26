// Physical memory layout
//
// this SoC (JFPU-CNN-SOC, rv32 port):
//
// 00000000 -- on-chip memory: fw/ddrboot.c, which starts the image below
// 17000000 -- UART (the board's USB serial port)
// 19000000 -- microSD card controller (the SD = 1 build, sd.c)
// 1F000000 -- CLINT, inside the core
// 80000000 -- DDR2, through the CPU's caches
// 80100000 -- ddrboot's image header, then entry.S, the kernel text and
//             data (the file system image, RAMDISK, is in the data)
// end -- start of kernel page allocation area
// PHYSTOP -- end RAM used by the kernel

// the SoC's UART: a data register and a status register, no interrupt
// controller (the clock tick polls it, uart.c).
#define UART0 0x17000000L

// the microSD card controller (SD = 1 builds; elsewhere nothing answers: sd.c
// checks its ID register and the RAM disk is used instead).
#define SD0 0x19000000L

// the Ethernet controller (nic.c): registers and packet buffers, 64 KB
#define NIC0 0x18000000L
#define NIC_SIZE 0x10000

// core local interruptor (CLINT), which contains the timer.
#define CLINT 0x1F000000L
#define CLINT_MTIMECMP(hartid) (CLINT + 0x4000 + 8*(hartid))
#define CLINT_MTIME (CLINT + 0xBFF8) // microseconds since boot.

// the kernel expects there to be RAM
// for use by the kernel and user pages
// from physical address KERNBASE to PHYSTOP.
// (the first 1 MB of DDR2 is left to the SoC's accelerator weights.)
#define KERNBASE 0x80100000L
#define PHYSTOP (0x80000000L + PHYS_MB*1024*1024)

// map the trampoline page to the highest address,
// in both user and kernel space.
#define TRAMPOLINE (MAXVA - PGSIZE)

// map kernel stacks beneath the trampoline,
// each surrounded by invalid guard pages.
#define KSTACK(p) (TRAMPOLINE - ((p)+1)* 2*PGSIZE)

// User memory layout.
// Address zero first:
//   text
//   original data and bss
//   fixed-size stack
//   expandable heap
//   ...
//   TRAPFRAME (p->trapframe, used by the trampoline)
//   TRAMPOLINE (the same page as in the kernel)
#define TRAPFRAME (TRAMPOLINE - PGSIZE)
