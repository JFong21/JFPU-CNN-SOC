#include "types.h"
#include "param.h"
#include "memlayout.h"
#include "riscv.h"
#include "defs.h"

void main();
void timerinit();

// entry.S needs one stack per CPU.
__attribute__ ((aligned (16))) char stack0[4096 * NCPU];

// a scratch area per CPU for machine-mode timer interrupts.
uint32 timer_scratch[NCPU][9];

// assembly code in kernelvec.S for machine-mode timer interrupt.
extern void timervec();

// entry.S jumps here in machine mode on stack0.
void
start()
{
  // set M Previous Privilege mode to Supervisor, for mret.
  unsigned long x = r_mstatus();
  x &= ~MSTATUS_MPP_MASK;
  x |= MSTATUS_MPP_S;
  w_mstatus(x);

  // set M Exception Program Counter to main, for mret.
  // requires gcc -mcmodel=medany
  w_mepc((uint64)main);

  // disable paging for now.
  w_satp(0);

  // delegate all interrupts and exceptions to supervisor mode.
  w_medeleg(0xffff);
  w_mideleg(0xffff);
  w_sie(r_sie() | SIE_SEIE | SIE_STIE | SIE_SSIE);

  // configure Physical Memory Protection to give supervisor mode
  // access to all of physical memory.
  // (this SoC's core has no PMP entries: the CSRs read 0 and the writes are
  // ignored, and every access is allowed.)
  w_pmpaddr0(0xffffffffu);
  w_pmpcfg0(0xf);

  // ask for clock interrupts.
  timerinit();

  // keep each CPU's hartid in its tp register, for cpuid().
  int id = r_mhartid();
  w_tp(id);

  // switch to supervisor mode and jump to main().
  asm volatile("mret");
}

// arrange to receive timer interrupts.
// they will arrive in machine mode
// at timervec in kernelvec.S,
// which turns them into software interrupts for
// devintr() in trap.c.
void
timerinit()
{
  // each CPU has a separate source of timer interrupts.
  int id = r_mhartid();

  // ask the CLINT for a timer interrupt.
  // this SoC's mtime counts microseconds, so TICK_US is the tick (param.h).
  // rv32: mtime and mtimecmp are 64-bit, read and written as two words.
  int interval = TICK_US;
  volatile uint32 *mtime = (volatile uint32 *)CLINT_MTIME;
  volatile uint32 *cmp = (volatile uint32 *)CLINT_MTIMECMP(id);
  uint32 hi, lo;
  do {
    hi = mtime[1];
    lo = mtime[0];
  } while(mtime[1] != hi);
  uint32 nlo = lo + interval;
  cmp[0] = 0xffffffffu;
  cmp[1] = hi + (nlo < lo);
  cmp[0] = nlo;

  // prepare information in scratch[] for timervec.
  // scratch[0..3] : space for timervec to save registers.
  // scratch[4] : address of CLINT MTIMECMP register.
  // scratch[5] : desired interval (in microseconds) between timer interrupts.
  uint32 *scratch = &timer_scratch[id][0];
  scratch[4] = CLINT_MTIMECMP(id);
  scratch[5] = interval;
  // scratch[6] : why timervec raised the software interrupt, for devintr():
  //              bit 0 timer tick, bit 1 the Ethernet controller.
  // scratch[7] : address of the Ethernet controller's CTRL register, and
  // scratch[8] : the value timervec writes there to mask its interrupt
  //              (nic.c turns it back on once the receive ring is empty).
  scratch[6] = 0;
  scratch[7] = NIC0 + 0x04;
  scratch[8] = nic_ctrl_masked();
  w_mscratch((uint64)scratch);

  // set the machine-mode trap handler.
  w_mtvec((uint64)timervec);

  // enable machine-mode interrupts.
  w_mstatus(r_mstatus() | MSTATUS_MIE);

  // enable machine-mode timer interrupts, and, if this SoC has the Ethernet
  // controller (its ID register reads "NIC1"), the machine external
  // interrupt, which is then its line (hart 0's only; it stays low until
  // nicinit() turns on the controller's receive interrupt). In other builds
  // other devices may share the line, and timervec would mask the wrong
  // register, so it stays off.
  if(*(volatile uint32 *)NIC0 == 0x4E494331)
    w_mie(r_mie() | MIE_MTIE | MIE_MEIE);
  else
    w_mie(r_mie() | MIE_MTIE);
}
