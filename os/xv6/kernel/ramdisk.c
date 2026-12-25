//
// ramdisk: the file system image (fs.img, made by mkfs) linked into the
// kernel's data (fsimg.S), in place of xv6-riscv's virtio disk. Writes
// change the copy in memory only: the file system starts fresh at each boot.
// (rv32 port for JFPU-CNN-SOC; the old qemu -initrd ramdisk.c rewritten for
// the current buf.)
//

#include "types.h"
#include "riscv.h"
#include "defs.h"
#include "param.h"
#include "memlayout.h"
#include "spinlock.h"
#include "sleeplock.h"
#include "fs.h"
#include "buf.h"

extern char fsimg_start[], fsimg_end[];   // fsimg.S

void
ramdiskinit(void)
{
  if(fsimg_end - fsimg_start != FSSIZE * BSIZE)
    panic("ramdiskinit: fs.img size");
}

// write b to the disk if write is set, else read it.
void
ramdiskrw(struct buf *b, int write)
{
  if(!holdingsleep(&b->lock))
    panic("ramdiskrw: buf not locked");
  if(b->blockno >= FSSIZE)
    panic("ramdiskrw: blockno too big");

  char *addr = fsimg_start + b->blockno * BSIZE;

  if(write)
    memmove(addr, b->data, BSIZE);
  else
    memmove(b->data, addr, BSIZE);
}
