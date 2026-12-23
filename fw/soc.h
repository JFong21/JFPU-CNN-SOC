// MMIO map of the CNN SoC (spec 5.2, 6.2, 7). Every access goes through a
// volatile pointer, so polling loops are never hoisted.
#pragma once
#include <stdint.h>

#define REG(a) (*(volatile uint32_t *)(a))

// ---- GPIO ----------------------------------------------------------------
#define GPIO_BASE   0x10000000u
#define LEDS        REG(GPIO_BASE + 0x00)
#define CYCLES      REG(GPIO_BASE + 0x04)
#define SEG7        REG(GPIO_BASE + 0x08)
#define SEG7_BLANK  REG(GPIO_BASE + 0x0C)
#define SWITCHES    REG(GPIO_BASE + 0x10)
#define BUTTONS     REG(GPIO_BASE + 0x14)
#define SCRATCH     REG(GPIO_BASE + 0x18)   // simulation: writing it ends the run
#define CONSOLE     REG(GPIO_BASE + 0x1C)   // simulation: prints a byte

#define BTN_C 0x01u
#define BTN_U 0x02u
#define BTN_L 0x04u
#define BTN_R 0x08u
#define BTN_D 0x10u
#define BTN_PRESSED(b) ((b) << 8)            // sticky bits in BUTTONS, write 1 to clear

#define SIM_PASS 0x1u
#define SIM_FAIL 0xBADu

// ---- accelerator -----------------------------------------------------------
#define ACC_BASE    0x11000000u
#define ACC_CTRL    REG(ACC_BASE + 0x00)
#define ACC_STATUS  REG(ACC_BASE + 0x04)
#define ACC_CYCLES  REG(ACC_BASE + 0x08)
#define ACC_SHAPE_IN REG(ACC_BASE + 0x10)
#define ACC_SHAPE_K REG(ACC_BASE + 0x14)
#define ACC_MODE    REG(ACC_BASE + 0x18)
#define ACC_W_BASE  REG(ACC_BASE + 0x1C)
#define ACC_B_BASE  REG(ACC_BASE + 0x20)
#define ACC_REQ_M   REG(ACC_BASE + 0x24)
#define ACC_REQ_CFG REG(ACC_BASE + 0x28)
#define ACC_SCORE(i) REG(ACC_BASE + 0x40 + 4 * (i))
// the DDR2 build (accel_top WMEM = 1, guide 22); in the block RAM build these read 0
#define ACC_DDR_STAT  REG(ACC_BASE + 0x80)
#define ACC_DDR_RADDR REG(ACC_BASE + 0x84)
#define ACC_WSTALL    REG(ACC_BASE + 0x88)
#define ACC_WFILL     REG(ACC_BASE + 0x8C)
#define ACC_DDR_RDATA(i) REG(ACC_BASE + 0x90 + 4 * (i))
#define DDR_CALIB     0x1u
#define DDR_WR_IDLE   0x2u
#define DDR_RB_VALID  0x4u
#define DDR_OVF       0x8u
#define DDR_FILLING   0x10u
#define DDR_PRESENT   0x80000000u

#define CTRL_START    0x1u
#define MODE_ZSKIP    0x20u      // MODE[5]: skip all-zero feed cycles (the detector build, guide 30)
#define CTRL_SOFT_RST 0x2u
#define STATUS_BUSY   0x1u
#define STATUS_DONE   0x2u
#define STATUS_ERR    0x4u

#define ACT_BUF0    0x12000000u
#define ACT_BUF1    0x13000000u
#define ACT_BYTES   8192u
#define WBUF        0x14000000u
#define WBUF_BYTES  8192u
#define IMG_ROM     0x15000000u
#define BIAS_RAM    0x16000000u
#define BIAS_BYTES  256u

// ---- UART (1 Mbaud 8N1 over the board's USB port) ------------------------------
#define UART_BASE    0x17000000u
#define UART_DATA    REG(UART_BASE + 0x00)
#define UART_STATUS  REG(UART_BASE + 0x04)
#define UART_IRQ_EN  REG(UART_BASE + 0x08)      // [0] RX_IE (on at reset), [1] TX_IE
#define UART_IE_RX   0x1u                       // a received byte waits
#define UART_IE_TX   0x2u                       // the transmit FIFO is at most half full
#define UART_RX_VALID   0x1u
#define UART_TX_FULL    0x2u
#define UART_RX_OVERRUN 0x4u
#define UART_TX_IDLE    0x8u

static inline void uart_putc(uint8_t c) {
    while (UART_STATUS & UART_TX_FULL) ;
    UART_DATA = c;
}
static inline void uart_put32(uint32_t v) {
    for (int i = 0; i < 4; i++) { uart_putc((uint8_t)v); v >>= 8; }
}

// ---- simulation console -------------------------------------------------------
static inline void putc_(char c) { CONSOLE = (uint8_t)c; }
static inline void puts_(const char *s) { while (*s) putc_(*s++); }
static inline void puthex(uint32_t v) {
    for (int i = 28; i >= 0; i -= 4) putc_("0123456789abcdef"[(v >> i) & 0xF]);
}
static inline void putdec(uint32_t v) {      // subtract powers of ten: no divide (from before M)
    static const uint32_t p10[] = {1000000000u, 100000000u, 10000000u, 1000000u,
                                   100000u, 10000u, 1000u, 100u, 10u, 1u};
    int started = 0;
    for (int i = 0; i < 10; i++) {
        int d = 0;
        while (v >= p10[i]) { v -= p10[i]; d++; }
        if (d || started || i == 9) { putc_('0' + d); started = 1; }
    }
}
