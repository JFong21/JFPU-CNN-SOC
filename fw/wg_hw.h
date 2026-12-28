// Registers of the WireGuard unit in slot 8 (wg/rtl/wg_unit.sv, wg_engine.sv; guide 62).
#ifndef WG_HW_H
#define WG_HW_H
#include <stdint.h>
#include "soc.h"

#define WG_BASE       0x18000000u
#define WG_ID         REG(WG_BASE + 0x00)       // "WG01"
#define WG_CTRL       REG(WG_BASE + 0x04)       // [0] data plane on
#define WG_STATUS     REG(WG_BASE + 0x08)       // [0] MB_RX full [1] command busy [2] can send
#define WG_EVENTS     REG(WG_BASE + 0x0C)       // write 1 to clear, see WG_EV_*
#define WG_MYIP       REG(WG_BASE + 0x10)       // tunnel address
#define WG_ALNET      REG(WG_BASE + 0x14)       // the peer's allowed IPs: net, mask
#define WG_ALMASK     REG(WG_BASE + 0x18)
#define WG_PORTS      REG(WG_BASE + 0x1C)       // [15:0] listen port, [31:16] inner UDP echo port
#define WG_EPIP       REG(WG_BASE + 0x20)       // the peer's outer address (learned from packets)
#define WG_EPPORT     REG(WG_BASE + 0x24)
#define WG_SEND       REG(WG_BASE + 0x28)       // [1:0] current keypair slot, [8] valid
#define WG_NEXT       REG(WG_BASE + 0x2C)       // [1:0] next keypair slot (responder), [8] valid
#define WG_CMD        REG(WG_BASE + 0x30)       // [1:0] 1 TX_RAW / 2 TX_DATA, [26:16] length
#define WG_TXDIP      REG(WG_BASE + 0x34)       // TX_RAW's destination
#define WG_TXDPORT    REG(WG_BASE + 0x38)
#define WG_MRINFO     REG(WG_BASE + 0x3C)       // [10:0] length, [16] inner packet, [18:17] slot
#define WG_MRSIP      REG(WG_BASE + 0x40)
#define WG_MRSPORT    REG(WG_BASE + 0x44)
#define WG_RXDONE     REG(WG_BASE + 0x48)       // write: MB_RX is free again
#define WG_IRQEN      REG(WG_BASE + 0x4C)
#define WG_STAT(i)    REG(WG_BASE + 0x80 + 4 * (i))
#define WG_KEY(s, w)  REG(WG_BASE + 0x100 + 64 * (s) + 4 * (w))   // w 0-7 send, 8-15 receive
#define WG_X_K(i)     REG(WG_BASE + 0x200 + 4 * (i))
#define WG_X_U(i)     REG(WG_BASE + 0x220 + 4 * (i))
#define WG_X_START    REG(WG_BASE + 0x240)
#define WG_X_BUSY     REG(WG_BASE + 0x244)
#define WG_X_OUT(i)   REG(WG_BASE + 0x260 + 4 * (i))
#define WG_SLOT(s)    REG(WG_BASE + 0x400 + 32 * (s))         // [0] valid [1] fresh (write) [2] confirmed
#define WG_SLOT_LOCAL(s)  REG(WG_BASE + 0x404 + 32 * (s))
#define WG_SLOT_REMOTE(s) REG(WG_BASE + 0x408 + 32 * (s))
#define WG_SLOT_CTR(s)    REG(WG_BASE + 0x40C + 32 * (s))     // send counter, low word
#define WG_SLOT_CTRH(s)   REG(WG_BASE + 0x410 + 32 * (s))
#define WG_SLOT_RXN(s)    REG(WG_BASE + 0x414 + 32 * (s))     // packets authenticated
#define WG_MB_RX      ((volatile uint32_t *)(WG_BASE + 0x800))
#define WG_MB_TX      ((volatile uint32_t *)(WG_BASE + 0x1000))

#define WG_EV_RX      0x01u     // a data message authenticated
#define WG_EV_TX      0x02u     // a data message went out
#define WG_EV_CONFIRM 0x04u     // the next keypair became current
#define WG_EV_NOKEY   0x08u     // a packet couldn't be sent: no usable current keypair
#define WG_EV_MBRX    0x10u     // MB_RX holds something
#define WG_EV_CMD     0x20u     // a command finished

enum { WS_RX, WS_DATA_OK, WS_AUTH, WS_REPLAY, WS_BAD, WS_HS, WS_HS_DROP, WS_TX, WS_NOKEY,
       WS_IN_DROP, WS_IN_CPU, WS_ECHO, WS_KEEPALIVE, WS_CPU_DROP, WS_TOOBIG, WS_N };

// X25519 in hardware: out = scalar * u (RFC 7748), 127,738 clocks whatever the input
static void wg_x25519(uint8_t out[32], const uint8_t k[32], const uint8_t u[32]) {
    for (int i = 0; i < 8; i++) {
        WG_X_K(i) = (uint32_t)k[4*i] | ((uint32_t)k[4*i+1] << 8) | ((uint32_t)k[4*i+2] << 16) | ((uint32_t)k[4*i+3] << 24);
        WG_X_U(i) = (uint32_t)u[4*i] | ((uint32_t)u[4*i+1] << 8) | ((uint32_t)u[4*i+2] << 16) | ((uint32_t)u[4*i+3] << 24);
    }
    WG_X_START = 1;
    while (WG_X_BUSY) ;
    for (int i = 0; i < 8; i++) {
        uint32_t v = WG_X_OUT(i);
        out[4*i] = (uint8_t)v; out[4*i+1] = (uint8_t)(v >> 8);
        out[4*i+2] = (uint8_t)(v >> 16); out[4*i+3] = (uint8_t)(v >> 24);
    }
}
#endif
