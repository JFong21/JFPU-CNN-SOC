// Network interface self-test (manycore/dv/test_demo.py, docs/learn/66). Tile 0 checks every
// register of its noc_ni and the corner cases; the other tiles echo packets back with every
// word plus one. Prints "ok <name>" or "FAIL <name>" per check, then "DONE".
#include "mc.h"

static int fails;
static void check(const char *name, int ok) {
    puts_(ok ? "ok " : "FAIL "); puts_(name); puts_("\r\n");
    fails += !ok;
}

static void echo(void) {
    uint32_t b[MC_MAXW];
    for (;;) {
        uint32_t h = mc_recv(b, MC_MAXW);
        uint32_t n = HDR_LEN(h);
        if (HDR_TAG(h) == 0x33) {           // flood the asker: 12 packets of 64 words
            for (uint32_t i = 0; i < MC_MAXW; i++) b[i] = i * 7u;
            for (uint32_t k = 0; k < 12; k++) mc_send(mc_src(h), k, b, MC_MAXW);
            continue;
        }
        for (uint32_t i = 0; i < n; i++) b[i] += 1;
        mc_led(1);
        mc_send(mc_src(h), HDR_TAG(h) ^ 0x80, b, n);
    }
}

int main(void) {
    uint32_t id = mc_id();
    if (id != 0) echo();
    uint32_t w = mc_w(), h = mc_h(), nt = w * h;
    uint32_t b[MC_MAXW + 2];

    check("id", NI_ID == ((w << 24) | (h << 16)) && nt >= 1 && mc_id() == 0);
    check("rx empty", (NI_STATUS & (ST_RX_AVAIL | ST_TX_BUSY | ST_TX_ERR | ST_RX_LAST)) == 0 &&
                      (NI_STATUS >> 16) == 0);
    check("rxdata empty reads 0", NI_RXDATA == 0);
    NI_LED = 1;
    check("led", NI_LED == 1);
    NI_LED = 0;

    // to ourselves: header + payload come back through the local port
    for (uint32_t i = 0; i < 5; i++) NI_TXDATA = 0x1000u + i;
    NI_SEND = 0x5Au;                                    // dx = dy = 0: us, tag 0x5A
    while (((NI_STATUS >> 16) & 0xFFFFu) < 6) ;
    uint32_t hd = NI_RXDATA;
    check("self header", hd == 0x00000000u + (5u << 8) + 0x5Au);
    int ok = 1;
    for (uint32_t i = 0; i < 5; i++) {
        if (i == 4) ok &= (NI_STATUS & ST_RX_LAST) != 0;
        else        ok &= (NI_STATUS & ST_RX_LAST) == 0;
        ok &= NI_RXDATA == 0x1000u + i;
    }
    check("self payload + RX_LAST", ok && !(NI_STATUS & ST_RX_AVAIL));

    // header only (len 0): one flit with last
    NI_SEND = 0x07u;
    while (!(NI_STATUS & ST_RX_AVAIL)) ;
    check("empty packet is one flit", (NI_STATUS & ST_RX_LAST) && NI_RXDATA == 0x07u &&
                                      !(NI_STATUS & ST_RX_AVAIL));

    // a destination outside the mesh: TX_ERR, nothing sent, words dropped
    NI_TXDATA = 1; NI_TXDATA = 2;
    NI_SEND = (w << 28) | 0x01u;
    check("bad column sets TX_ERR", (NI_STATUS & ST_TX_ERR) && !(NI_STATUS & ST_TX_BUSY));
    NI_STATUS = ST_TX_ERR;
    check("TX_ERR clears", !(NI_STATUS & ST_TX_ERR));
    NI_SEND = (h << 24) | 0x02u;
    check("bad row sets TX_ERR", NI_STATUS & ST_TX_ERR);
    NI_STATUS = ST_TX_ERR;
    NI_SEND = 0x03u;                                    // the dropped words didn't stay
    while (!(NI_STATUS & ST_RX_AVAIL)) ;
    check("dropped words gone", NI_RXDATA == 0x03u && !(NI_STATUS & ST_RX_AVAIL));

    // 65 words: the 65th sets TX_ERR and is dropped; the 64 go
    for (uint32_t i = 0; i < MC_MAXW + 1; i++) NI_TXDATA = i;
    check("65th word sets TX_ERR", NI_STATUS & ST_TX_ERR);
    NI_STATUS = ST_TX_ERR;
    NI_SEND = 0x04u;
    hd = mc_recv(b, MC_MAXW + 2);
    ok = HDR_LEN(hd) == MC_MAXW && HDR_TAG(hd) == 4;
    for (uint32_t i = 0; i < MC_MAXW; i++) ok &= b[i] == i;
    check("64-word packet", ok);

    // every other tile: a 64-word packet there and back, payload + 1 each way
    ok = 1;
    for (uint32_t t = 1; t < nt; t++) {
        for (uint32_t i = 0; i < MC_MAXW; i++) b[i] = t * 1000u + i;
        mc_send(t, 0x11, b, MC_MAXW);
        hd = mc_recv(b, MC_MAXW);
        ok &= mc_src(hd) == t && HDR_LEN(hd) == MC_MAXW && HDR_TAG(hd) == 0x91;
        for (uint32_t i = 0; i < MC_MAXW; i++) ok &= b[i] == t * 1000u + i + 1;
    }
    check("echo from every tile", ok);

    // a burst to everyone at once, then collect: replies from many tiles interleave in time
    // but every packet arrives whole
    ok = 1;
    for (uint32_t t = 1; t < nt; t++) {
        for (uint32_t i = 0; i < 16; i++) b[i] = (t << 8) | i;
        mc_send(t, 0x22, b, 16);
    }
    uint32_t seen = 0;
    for (uint32_t k = 1; k < nt; k++) {
        hd = mc_recv(b, 16);
        uint32_t t = mc_src(hd);
        ok &= HDR_LEN(hd) == 16 && !(seen & (1u << t));
        seen |= 1u << t;
        for (uint32_t i = 0; i < 16; i++) ok &= b[i] == ((t << 8) | i) + 1;
    }
    check("burst to all, replies whole", ok && seen == ((1u << nt) - 2u));

    // another tile floods us past our receive buffer (512 words; 12 packets of 65 flits = 780):
    // the network holds the rest until we read. (Sending that much to ourselves without reading
    // would lock up: our own sending would wait for our own reading, guide 66)
    ok = 1;
    if (nt > 1) {
        mc_send(nt - 1, 0x33, 0, 0);
        for (volatile int d = 0; d < 6000; d++) ;
        ok &= (NI_STATUS >> 16) == 512 + 1;             // full (512 + the output register)
    }
    for (int k = 0; k < (nt > 1 ? 12 : 0); k++) {
        uint32_t c[MC_MAXW];
        hd = mc_recv(c, MC_MAXW);
        ok &= HDR_TAG(hd) == (uint32_t)k && HDR_LEN(hd) == MC_MAXW;
        for (uint32_t i = 0; i < MC_MAXW; i++) ok &= c[i] == i * 7u;
    }
    check("receive buffer full: backs up, nothing lost", ok);

    puts_(fails ? "FAILED\r\n" : "ALL OK\r\n");
    puts_("DONE\r\n");
    uart_drain();
    for (;;) ;
}
