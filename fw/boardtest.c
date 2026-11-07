// Board-level pin test for dv/tests/test_board.py: the board tops (board/*.sv) with their
// clocking and reset around the real core and fabric. Mirrors the pins so the testbench can
// see every one move:
//   LED[14:0] = SW[14:0], LED15 = SW15 ^ MDIO in (in the default build that read hits the
//   default slave, whose bit 3 is 1)
//   7-seg: 0x01234567 with SW0 down, 0x89ABCDEF with SW0 up, no digit blanked
//   UART: every byte received is sent back
//   detector build: video_eth's PHY register = SW[12:8] (MDC, MDIO out, MDIO drive, -, PHY
//   reset release), and SW13 up sends the TX RAM's first 64 bytes (once per press)
#include "soc.h"

#define ETH_STATUS REG(0x15080000u)
#define ETH_TX_LEN REG(0x1508000Cu)
#define ETH_PHY    REG(0x15080010u)

void main(void) {
    uint32_t sent = 0;
    SEG7_BLANK = 0;
    for (;;) {
        uint32_t s = SWITCHES;
        uint32_t mdio = (ETH_PHY >> 3) & 1;
        LEDS = s ^ (mdio << 15);
        SEG7 = (s & 1) ? 0x89ABCDEFu : 0x01234567u;
        ETH_PHY = (s >> 8) & 0x1F;
        if ((s & 0x2000u) && !sent) { ETH_TX_LEN = 64; sent = 1; }
        if (!(s & 0x2000u)) sent = 0;
        if (UART_STATUS & UART_RX_VALID) uart_putc((uint8_t)UART_DATA);
    }
}
