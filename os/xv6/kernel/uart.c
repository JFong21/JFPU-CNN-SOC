//
// low-level driver routines for this SoC's UART (JFPU-CNN-SOC, rv32 port).
//
// The xv6-riscv original drives a 16550a with interrupts and a transmit
// buffer. This UART is simpler: a data register (a write sends a byte, a
// read takes the oldest received byte) and a status register, with FIFOs
// behind both. There's no interrupt controller for supervisor mode, so:
//   - output spins while the transmit FIFO is full (10 us a byte at the
//     board's 1 Mbaud, a few cycles in the simulation);
//   - input is polled: devintr() calls uartintr() on every clock tick.
//
#include "types.h"
#include "param.h"
#include "memlayout.h"
#include "riscv.h"
#include "spinlock.h"
#include "proc.h"
#include "defs.h"

#define Reg(reg) ((volatile uint32 *)(UART0 + (reg)))

#define DATA   0x0                // write: send a byte; read: the next received byte
#define STATUS 0x4
#define STATUS_RX_VALID (1<<0)    // a received byte waits in DATA
#define STATUS_TX_FULL  (1<<1)    // the transmit FIFO can't take another byte
#define IRQ_EN 0x8                // interrupt enables (left off)

#define ReadReg(reg) (*(Reg(reg)))
#define WriteReg(reg, v) (*(Reg(reg)) = (v))

struct spinlock uart_tx_lock;

extern volatile int panicked; // from printf.c

void
uartinit(void)
{
  WriteReg(IRQ_EN, 0);
  initlock(&uart_tx_lock, "uart");
}

static void
uartsend(int c)
{
  if(panicked){
    for(;;)
      ;
  }
  while(ReadReg(STATUS) & STATUS_TX_FULL)
    ;
  WriteReg(DATA, c & 0xff);
}

// send a character, for write() to the console.
void
uartputc(int c)
{
  acquire(&uart_tx_lock);
  uartsend(c);
  release(&uart_tx_lock);
}

// the same without the lock, for kernel printf() and to echo characters.
void
uartputc_sync(int c)
{
  push_off();
  uartsend(c);
  pop_off();
}

// read one input character from the UART.
// return -1 if none is waiting.
int
uartgetc(void)
{
  if(ReadReg(STATUS) & STATUS_RX_VALID)
    return ReadReg(DATA) & 0xff;
  return -1;
}

// hand every waiting input character to the console.
// called from devintr() on each clock tick.
void
uartintr(void)
{
  while(1){
    int c = uartgetc();
    if(c == -1)
      break;
    consoleintr(c);
  }
}
