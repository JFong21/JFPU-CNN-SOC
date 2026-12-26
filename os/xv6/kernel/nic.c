//
// nic: the SoC's Ethernet controller (nic/rtl/nic.sv, JFPU-CNN-SOC guide 45).
//
// The controller holds the frames itself: 8 receive buffers in a ring and 4
// transmit buffers, all in its register window, which is uncached
// peripheral space. So the driver copies frames with word loads and stores
// and never has to think about the CPU's caches, on one hart or two.
//
// Receive is interrupt-driven, though this SoC has no interrupt controller
// for supervisor mode: the controller's line is the core's machine external
// interrupt. timervec (kernelvec.S), the kernel's machine-mode handler,
// masks the controller's interrupt, leaves a flag for this hart and raises a
// supervisor software interrupt; devintr() sees the flag and calls nicintr().
// nicintr() empties the ring and turns the interrupt back on.
//
// Receive livelock: a flood of frames could keep the CPU in nicintr()
// forever. So one call takes at most one ring's worth (8 frames); if the
// ring still isn't empty after that, the interrupt stays off and the clock
// tick (devintr, every 2 ms) polls instead until the ring drains. Under a
// flood the controller drops what doesn't fit (its RXNOBUF counter) and the
// rest of the system keeps running.
//
#include "types.h"
#include "param.h"
#include "memlayout.h"
#include "riscv.h"
#include "spinlock.h"
#include "defs.h"
#include "net.h"

#define Reg(off) (*(volatile uint32 *)(NIC0 + (off)))

// registers (nic/rtl/nic_pkg.sv)
#define ID       0x00
#define CTRL     0x04
#define STATUS   0x08
#define MAC0     0x0C
#define MAC1     0x10
#define RXPTR    0x14
#define RXLEN    0x18
#define RXPOP    0x1C
#define TXPTR    0x20
#define TXSEND   0x24
#define RXOK     0x30
#define RXNOBUF  0x34
#define RXBAD    0x38
#define RXFILT   0x3C
#define TXOK     0x40
#define TX_BASE  0x4000
#define RX_BASE  0x8000
#define BUF      0x800
#define RX_SLOTS 8
#define TX_SLOTS 4

#define NIC_ID      0x4E494331     // "NIC1"
#define CTRL_RXEN   (1 << 0)
#define CTRL_RXIE   (1 << 3)
#define CTRL_PHYRUN (1 << 5)
#define ST_TXFULL   (1 << 1)

int nic_present;
static struct spinlock rxlock, txlock;
static uint32 rxbuf[ETH_FRAME / 4 + 1];   // one received frame, under rxlock
static uint32 polls;

int
nicinit(void)
{
  if(Reg(ID) != NIC_ID)
    return -1;
  initlock(&rxlock, "nicrx");
  initlock(&txlock, "nictx");
  uchar mac[6] = NET_MAC;
  Reg(CTRL) = 0;
  Reg(MAC0) = mac[0] | mac[1] << 8 | mac[2] << 16 | (uint32)mac[3] << 24;
  Reg(MAC1) = mac[4] | mac[5] << 8;
  // drop anything that arrived before now
  while(Reg(RXPTR) >> 16 & 0xF)
    Reg(RXPOP) = 0;
  nic_present = 1;
  Reg(CTRL) = CTRL_RXEN | CTRL_PHYRUN | CTRL_RXIE;
  printf("nic: %x:%x:%x:%x:%x:%x\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return 0;
}

// the CTRL value timervec writes to mask the interrupt (start.c gives it to timervec)
uint32
nic_ctrl_masked(void)
{
  return CTRL_RXEN | CTRL_PHYRUN;
}

// take up to one ring's worth of frames; then re-arm the interrupt if the
// ring is empty, else leave the rest to the next clock tick
static void
nic_rx(void)
{
  int n = 0;
  acquire(&rxlock);
  while(n < RX_SLOTS && (Reg(RXPTR) >> 16 & 0xF) != 0){
    uint32 ptr = Reg(RXPTR);
    uint32 len = Reg(RXLEN) & 0x7FF;
    volatile uint32 *src = (volatile uint32 *)(NIC0 + RX_BASE + (ptr & (RX_SLOTS - 1)) * BUF);
    // the controller only keeps frames of 60..1518 bytes; a VLAN frame's
    // last 4 bytes don't fit an untagged MTU and the stack drops it anyway
    if(len > ETH_FRAME)
      len = ETH_FRAME;
    for(int i = 0; i < (len + 3) / 4; i++)
      rxbuf[i] = src[i];
    Reg(RXPOP) = 0;
    n++;
    net_rx((uchar *)rxbuf, len);
  }
  if((Reg(RXPTR) >> 16 & 0xF) == 0)
    Reg(CTRL) = CTRL_RXEN | CTRL_PHYRUN | CTRL_RXIE;
  release(&rxlock);
}

// the controller's interrupt, forwarded by timervec
void
nicintr(void)
{
  if(nic_present)
    nic_rx();
}

// every clock tick, on hart 0: frames the interrupt left behind
void
nicpoll(void)
{
  if(!nic_present)
    return;
  if((Reg(CTRL) & CTRL_RXIE) == 0 || (Reg(RXPTR) >> 16 & 0xF) != 0){
    polls++;
    nic_rx();
  }
}

// send one frame of len bytes (14..1514): frame must be word-aligned.
// Waits for a free transmit buffer; a frame takes at most 123 us on the
// wire, so this spins briefly at worst. Returns 0, or -1 if the controller
// never frees a buffer (no link would do it).
int
nic_transmit(uchar *frame, int len)
{
  if(!nic_present || len < ETH_HLEN || len > ETH_FRAME)
    return -1;
  acquire(&txlock);
  int spins = 0;
  while(Reg(STATUS) & ST_TXFULL){
    if(++spins > 1000000){
      release(&txlock);
      return -1;
    }
  }
  uint32 slot = Reg(TXPTR) & (TX_SLOTS - 1);
  volatile uint32 *dst = (volatile uint32 *)(NIC0 + TX_BASE + slot * BUF);
  uint32 *src = (uint32 *)frame;
  for(int i = 0; i < (len + 3) / 4; i++)
    dst[i] = src[i];
  Reg(TXSEND) = len;
  release(&txlock);
  return 0;
}

void
nic_stats(struct netstat *st)
{
  if(!nic_present)
    return;
  st->nic_rxok = Reg(RXOK);
  st->nic_rxnobuf = Reg(RXNOBUF);
  st->nic_rxbad = Reg(RXBAD);
  st->nic_rxfilt = Reg(RXFILT);
  st->nic_txok = Reg(TXOK);
  st->nic_polls = polls;
}
