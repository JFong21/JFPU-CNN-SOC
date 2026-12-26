#include "types.h"
#include "param.h"
#include "memlayout.h"
#include "riscv.h"
#include "defs.h"

volatile static int started = 0;

// start() jumps here in supervisor mode on all CPUs.
void
main()
{
  if(cpuid() == 0){
    consoleinit();
    printfinit();
    printf("\n");
    printf("xv6 kernel is booting\n");
    printf("\n");
    kinit();         // physical page allocator
    kvminit();       // create kernel page table
    kvminithart();   // turn on paging
    procinit();      // process table
    trapinit();      // trap vectors
    trapinithart();  // install kernel trap vector
    binit();         // buffer cache
    iinit();         // inode table
    fileinit();      // file table
    if(sdinit() < 0) // the microSD card, if this SoC build has its controller ...
      ramdiskinit(); // ... else the file system image linked into the kernel
    netinit();       // sockets, ARP table
    nicinit();       // the Ethernet controller, if this SoC build has one (nic.c)
    userinit();      // first user process
    __sync_synchronize();
    started = 1;
  } else {
    while(started == 0)
      ;
    __sync_synchronize();
    printf("hart %d starting\n", cpuid());
    kvminithart();    // turn on paging
    trapinithart();   // install kernel trap vector
  }

  scheduler();        
}
