//
// sd: the microSD card as xv6's disk (JFPU-CNN-SOC guide 44), through the
// SoC's SPI-mode card controller (sd/rtl/sd_spi.sv) at SD0. The controller
// runs one whole SD command at a time (command, response, a 512-byte block
// with its CRC16, the card's busy time) and holds the block in a buffer that
// this driver copies in and out with word loads and stores.
//
// The disk is the SoC build's choice: with no controller (ID doesn't
// answer) the kernel falls back to the RAM disk (ramdisk.c), so one kernel
// image runs on both builds.
//
// Polled, not interrupt-driven: there's no interrupt controller for
// supervisor mode on this SoC (the same reason the UART is polled), and a
// block is ~200 us at 25 MHz. A process waiting in sdrw() spins with
// interrupts on, so the clock tick still preempts it (kerneltrap yields)
// and other processes run; the card's long write busy times (up to 250 ms
// on real cards) cost CPU, not responsiveness.
//
// xv6 blocks are 1024 bytes (BSIZE), two card sectors, written one after the
// other. That's safe for the log (log.c): the commit record, the log header,
// fits in the first sector of its block, so a power cut between the two
// halves can't make half a commit.
//
// Errors: every command checks the controller's status (timeouts, CRC16
// mismatch, the card's error token, a refused write) and R1. A failed
// sector is retried; after a timeout the card is powered off and started
// over first, since it may be stuck half-way through a command. Five
// failures in a row are a panic.
//
#include "types.h"
#include "param.h"
#include "memlayout.h"
#include "riscv.h"
#include "spinlock.h"
#include "sleeplock.h"
#include "fs.h"
#include "buf.h"
#include "defs.h"

#define Reg(off) (*(volatile uint32 *)(SD0 + (off)))

// registers (sd/rtl/sd_pkg.sv)
#define ID       0x000
#define CTRL     0x004
#define CLKDIV   0x008
#define ARG      0x00C
#define CMD      0x010
#define STATUS   0x014
#define RESP0    0x018
#define RESP1    0x01C
#define DLEN     0x020
#define TIMEOUT  0x024
#define TOKEN    0x028
#define BUF      0x800

#define SD_ID      0x53445031      // "SDP1"
#define CTRL_PWR   (1 << 0)
#define CMD_INIT   (1 << 10)
#define ST_DONE    (1 << 1)
#define ST_ERR     (1 << 2)
#define ST_RTO     (1 << 8)        // no response
#define ST_BTO     (1 << 14)       // busy timeout
#define ST_NOCARD  (1 << 16)
#define ST_CD      (1 << 24)

// CMD fields: response type, data direction
#define RT_R1 0
#define RT_R3 3
#define DT_NONE  0
#define DT_READ  1
#define DT_WRITE 2

#define SECS (BSIZE / 512)         // card sectors per xv6 block

static struct sleeplock sdlock;
static int    sd_on;               // the card is the disk
static int    hc;                  // block addresses (SDHC/SDXC), else byte addresses
static uint32 base;                // the file system's first sector (the partition)
static uint32 nsec;                // the card's size in sectors
static uint32 n_rd, n_wr, n_retry;

static uint32
sdcmd(int idx, uint32 arg, int rt, int dt)
{
  uint32 st;

  Reg(ARG) = arg;
  Reg(CMD) = idx | (rt << 6) | (dt << 8);
  while(((st = Reg(STATUS)) & ST_DONE) == 0)
    ;
  Reg(STATUS) = ST_DONE;
  return st;
}

static int
r1(void)
{
  return Reg(RESP0) & 0xff;
}

// a command that must succeed with R1 = r
static int
cmd_ok(int idx, uint32 arg, int rt, int dt, int r)
{
  uint32 st = sdcmd(idx, arg, rt, dt);
  return (st & ST_ERR) == 0 && r1() == r;
}

static void
buf_in(const uchar *p, int n)      // memory -> controller
{
  for(int i = 0; i < n; i += 4)
    Reg(BUF + i) = p[i] | (p[i+1] << 8) | (p[i+2] << 16) | ((uint32)p[i+3] << 24);
}

static void
buf_out(uchar *p, int n)           // controller -> memory
{
  for(int i = 0; i < n; i += 4){
    uint32 w = Reg(BUF + i);
    p[i] = w; p[i+1] = w >> 8; p[i+2] = w >> 16; p[i+3] = w >> 24;
  }
}

// the SD spec's SPI start-up (4.2, 7.2.1): power, the supply's ramp + 1 ms, >= 74 clocks with
// CS high, CMD0 (SPI mode), CMD8 (a 2.0 card?), ACMD41 until it is ready,
// CMD58 (block or byte addresses), CMD59 (CRCs on), then full speed.
// Returns 0 when the card is ready.
static int
sdstart(void)
{
  int i, v2;

  if(Reg(CTRL) & CTRL_PWR){
    // power off for a while: the card forgets any half-done command. The
    // spec (6.4.1.2) wants the supply under 0.5 V for 1 ms; how fast the
    // board's supply falls is unmeasured, so this waits several ms (a bus
    // read is at least one clock: 200,000 of them are >= 2 ms at 100 MHz)
    Reg(CTRL) = 0;
    for(i = 0; i < 200000; i++)
      (void)Reg(ID);
  }
  Reg(CLKDIV) = 124;               // 400 kHz until it is initialized (CLKDIV's reset value)
  Reg(CTRL) = CTRL_PWR;
  if((Reg(STATUS) & ST_CD) == 0)
    return -1;
  // INIT is 80 clocks at 400 kHz, 200 us, so it doubles as a timer. The spec
  // (6.4.1.1) lets the supply take up to 35 ms to ramp up and then wants 1 ms
  // more before the 74 clocks; the board's ramp is unmeasured, so wait it all
  // out: 180 x 200 us = 36 ms, the last INIT giving the card its clocks
  for(i = 0; i < 180; i++){
    Reg(CMD) = CMD_INIT;
    while((Reg(STATUS) & ST_DONE) == 0)
      ;
    Reg(STATUS) = ST_DONE;
  }
  for(i = 0; !cmd_ok(0, 0, RT_R1, DT_NONE, 0x01); i++)
    if(i == 9)
      return -1;
  // CMD8: a version 2.0 card echoes the voltage and the pattern; 1.x calls it illegal
  if(sdcmd(8, 0x1AA, RT_R3, DT_NONE) & ST_ERR)
    return -1;
  v2 = (r1() & 0x04) == 0;
  if(v2 && (Reg(RESP1) & 0xfff) != 0x1AA)
    return -1;
  // ACMD41 with HCS (we handle high capacity) until the card leaves the idle state (~1 s at most)
  for(i = 0; ; i++){
    sdcmd(55, 0, RT_R1, DT_NONE);
    if(cmd_ok(41, v2 ? (1 << 30) : 0, RT_R1, DT_NONE, 0x00))
      break;
    if(i == 4000)
      return -1;
  }
  if(!cmd_ok(58, 0, RT_R3, DT_NONE, 0x00))
    return -1;
  hc = v2 && ((Reg(RESP1) >> 30) & 1);
  if(!cmd_ok(59, 1, RT_R1, DT_NONE, 0x00))      // CRCs on, both ways
    return -1;
  if(!hc && !cmd_ok(16, 512, RT_R1, DT_NONE, 0x00))
    return -1;
  Reg(CLKDIV) = 1;                 // 25 MHz (the default speed's limit)
  return 0;
}

// one 512-byte sector, retried; the caller holds sdlock (or is the boot code)
static void
sdsector(uint32 sec, uchar *p, int write)
{
  uint32 st, addr;

  for(int try = 0; ; try++){
    addr = hc ? sec : sec * 512;
    if(write){
      buf_in(p, 512);
      st = sdcmd(24, addr, RT_R1, DT_WRITE);
    } else {
      st = sdcmd(17, addr, RT_R1, DT_READ);
    }
    if((st & ST_ERR) == 0 && r1() == 0){
      if(!write)
        buf_out(p, 512);
      if(write) n_wr++; else n_rd++;
      return;
    }
    n_retry++;
    printf("sd: %s sector %d failed (status 0x%x, R1 0x%x, token 0x%x), retrying\n",
           write ? "write" : "read", sec, st, r1(), Reg(TOKEN) & 0xff);
    if(try == 4)
      panic("sd: disk error");
    if(st & (ST_RTO | ST_BTO | ST_NOCARD)){
      // the card stopped answering, or is still busy: start it over
      if(sdstart() < 0)
        printf("sd: the card did not restart\n");
    }
  }
}

// is there a card controller with a card that holds a file system? Called
// once at boot, before there are processes.
int
sdinit(void)
{
  static uchar sec0[512];
  uint32 st;

  if(Reg(ID) != SD_ID)
    return -1;                     // no controller in this build
  initsleeplock(&sdlock, "sd");
  // the start-token and busy timeout: the controller's reset value is 0.5 s,
  // exactly the spec's longest write busy (SDXC, 4.6.2.2), and running out of
  // it power-cycles the card (sdsector), which would cut a write that was
  // still programming. Twice that, so only a broken card gets there
  Reg(TIMEOUT) = 2 * (Reg(TIMEOUT) & 0xffffff);
  if(sdstart() < 0){
    printf("sd: no card (status 0x%x)\n", Reg(STATUS));
    Reg(CTRL) = 0;
    return -1;
  }
  // the size, from the CSD (16 bytes, with a CRC16 like any block: retried)
  Reg(DLEN) = 16;
  for(int try = 0; ; try++){
    st = sdcmd(9, 0, RT_R1, DT_READ);
    if((st & ST_ERR) == 0 && r1() == 0)
      break;
    n_retry++;
    printf("sd: CSD read failed (status 0x%x), retrying\n", st);
    if(try == 4){
      Reg(DLEN) = 512;
      return -1;
    }
  }
  Reg(DLEN) = 512;
  buf_out(sec0, 16);
  if((sec0[0] >> 6) == 1)          // CSD 2.0: (C_SIZE + 1) x 512 KB
    nsec = ((((uint32)sec0[7] & 0x3f) << 16 | sec0[8] << 8 | sec0[9]) + 1) * 1024;
  else                             // CSD 1.0: (C_SIZE + 1) x 2^(C_SIZE_MULT + 2) x 2^READ_BL_LEN
    nsec = ((((uint32)sec0[6] & 3) << 10 | sec0[7] << 2 | sec0[8] >> 6) + 1)
           << (((sec0[9] & 3) << 1 | sec0[10] >> 7) + 2 + (sec0[5] & 0xf) - 9);
  // a partition table? the file system is in the first partition of type 0xDA
  // ("non-FS data"), else the card starts with it
  sdsector(0, sec0, 0);
  base = 0;
  if(sec0[510] == 0x55 && sec0[511] == 0xAA){
    for(int i = 0; i < 4; i++){
      uchar *e = sec0 + 446 + 16 * i;
      if(e[4] == 0xDA){
        base = e[8] | e[9] << 8 | e[10] << 16 | (uint32)e[11] << 24;
        break;
      }
    }
  }
  if(base + FSSIZE * SECS > nsec){
    printf("sd: the file system doesn't fit on the card\n");
    return -1;
  }
  printf("sd: %d KB %s card, file system at sector %d\n", nsec / 2, hc ? "SDHC" : "SDSC", base);
  sd_on = 1;
  return 0;
}

int
sdactive(void)
{
  return sd_on;
}

void
sdrw(struct buf *b, int write)
{
  if(!holdingsleep(&b->lock))
    panic("sdrw: buf not locked");
  if(b->blockno >= FSSIZE)
    panic("sdrw: blockno too big");
  acquiresleep(&sdlock);
  for(int h = 0; h < SECS; h++)
    sdsector(base + b->blockno * SECS + h, b->data + 512 * h, write);
  releasesleep(&sdlock);
}

void
sdstats(void)
{
  printf("sd: %d sectors read, %d written, %d retries\n", n_rd, n_wr, n_retry);
}
