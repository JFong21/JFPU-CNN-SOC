// The many-core chip's firmware library (docs/learn/66): who am I, send and receive packets
// through the tile's network interface, and (tile 0) print on the UART.
#pragma once
#include <stdint.h>

#define NI_BASE   0x10000000u
#define UART_BASE 0x17000000u
#define REG(a)    (*(volatile uint32_t *)(a))

#define NI_TXDATA REG(NI_BASE + 0x00)
#define NI_SEND   REG(NI_BASE + 0x04)
#define NI_STATUS REG(NI_BASE + 0x08)
#define NI_RXDATA REG(NI_BASE + 0x0C)
#define NI_ID     REG(NI_BASE + 0x10)
#define NI_LED    REG(NI_BASE + 0x14)

#define ST_RX_AVAIL 0x1u
#define ST_TX_BUSY  0x2u
#define ST_TX_ERR   0x4u
#define ST_RX_LAST  0x8u

#define HDR_SX(h)   (((h) >> 20) & 0xFu)
#define HDR_SY(h)   (((h) >> 16) & 0xFu)
#define HDR_LEN(h)  (((h) >> 8) & 0xFFu)
#define HDR_TAG(h)  ((h) & 0xFFu)

#define MC_MAXW 64                       // payload words a packet can carry (noc_ni TXW)

static inline uint32_t mc_id(void) {
    uint32_t v;
    __asm__ volatile ("csrr %0, mhartid" : "=r"(v));
    return v;
}
static inline uint32_t mc_cycles(void) {
    uint32_t v;
    __asm__ volatile ("csrr %0, mcycle" : "=r"(v));
    return v;
}
static inline uint32_t mc_w(void) { return NI_ID >> 24; }
static inline uint32_t mc_h(void) { return (NI_ID >> 16) & 0xFFu; }
static inline uint32_t mc_ntiles(void) { uint32_t id = NI_ID; return (id >> 24) * ((id >> 16) & 0xFFu); }
// the tile number a header's source has
static inline uint32_t mc_src(uint32_t hdr) { return HDR_SY(hdr) * mc_w() + HDR_SX(hdr); }
static inline void mc_led(int on) { NI_LED = (uint32_t)on; }

// send n (<= MC_MAXW) words to tile dst with a tag. Waits while the previous packet is still
// going out (a write would stall the bus anyway)
static inline void mc_send(uint32_t dst, uint32_t tag, const uint32_t *p, uint32_t n) {
    uint32_t w = mc_w();
    while (NI_STATUS & ST_TX_BUSY) ;
    for (uint32_t i = 0; i < n; i++) NI_TXDATA = p[i];
    NI_SEND = ((dst % w) << 28) | ((dst / w) << 24) | (tag & 0xFFu);
}
static inline void mc_send1(uint32_t dst, uint32_t tag, uint32_t v) { mc_send(dst, tag, &v, 1); }

static inline int mc_poll(void) { return NI_STATUS & ST_RX_AVAIL; }
static inline uint32_t mc_rxword(void) {
    while (!(NI_STATUS & ST_RX_AVAIL)) ;
    return NI_RXDATA;
}
// receive the next packet: returns its header; up to max payload words go to p, the rest of a
// longer packet is read and dropped
static inline uint32_t mc_recv(uint32_t *p, uint32_t max) {
    uint32_t h = mc_rxword();
    uint32_t n = HDR_LEN(h);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t v = mc_rxword();
        if (i < max) p[i] = v;
    }
    return h;
}

// ---- tile 0's console ----------------------------------------------------------------
static inline void putch(char c) {
    while (REG(UART_BASE + 4) & 2u) ;
    REG(UART_BASE) = (uint8_t)c;
}
static inline void puts_(const char *s) { while (*s) putch(*s++); }
static inline void putu(uint32_t v) {
    char b[11]; int i = 0;
    do { b[i++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (i) putch(b[--i]);
}
// v right-aligned in a field of w characters
static inline void putuw(uint32_t v, int w) {
    char b[11]; int i = 0;
    do { b[i++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    for (int k = i; k < w; k++) putch(' ');
    while (i) putch(b[--i]);
}
// x/100 as "a.bc"
static inline void putfix2(uint32_t v) {
    putu(v / 100u); putch('.'); putch((char)('0' + (v / 10u) % 10u)); putch((char)('0' + v % 10u));
}
static inline void uart_drain(void) { while (!(REG(UART_BASE + 4) & 8u)) ; }
