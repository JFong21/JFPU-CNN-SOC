// WireGuard endpoint firmware (the WireGuard build, soc WG = 1, guide 62).
//
// The hardware in slot 8 (wg/rtl) moves every transport message: it decrypts, checks the tag and
// the replay window, answers ping and UDP echo inside the tunnel, and encrypts. This program does
// the rest of WireGuard (the paper's sections 5.4 and 6):
//   - the Noise_IKpsk2 handshake, as responder (the PC starts it) and as initiator (when the
//     board has something to send and no keypair, and to rekey), with mac1 on every message;
//     BLAKE2s and the handshake's short ChaCha20-Poly1305 fields in software (wg_crypto.h), the
//     four Diffie-Hellman operations on the X25519 engine;
//   - installing each new keypair in one of the engine's four slots (current, previous, next,
//     one spare) and retiring old ones;
//   - the timers: rekey after REKEY_AFTER_TIME (initiator), keys refused after REJECT_AFTER_TIME,
//     initiation retries every REKEY_TIMEOUT for REKEY_ATTEMPT_TIME, a keepalive when data came
//     in and nothing went out for KEEPALIVE_TIMEOUT;
//   - inner packets the hardware doesn't answer: UDP to port 4000 gets a status line back.
// It prints what happens on the UART (and the simulation console).
//
// Switches (simulation: +sw=N): SW0 send a hello datagram to the peer at boot (so the board
// starts the first handshake), SW1 send a datagram every 2 s (keeps data flowing, so the board's
// own rekeys happen), SW15..8 stop after that many handshakes (0: never; simulation).
//
// TEST KEYS ONLY (wg_keys.h) and a weak random number source: see wg/README.md and guide 62.
#include <stdint.h>
#include "soc.h"
#include "wg_hw.h"
#include "wg_crypto.h"
#include "wg_keys.h"

// WG_TDIV > 1 makes every protocol timer that many times shorter (simulation runs ~100x slower
// than a board, so make wg-soc-test builds with WG_TDIV=100). WG_TAI_BASE: the TAI64N
// timestamps' seconds at reset (the build time); the board has no clock of its own
#ifndef WG_TDIV
#define WG_TDIV 1
#endif
#ifndef WG_TAI_BASE
#define WG_TAI_BASE 1798000000ull
#endif
#define TICKS_PER_S   ((uint64_t)CLK_HZ / WG_TDIV)
#define REKEY_AFTER_TIME    (120 * TICKS_PER_S)
#define REJECT_AFTER_TIME   (180 * TICKS_PER_S)
#define REKEY_ATTEMPT_TIME  (90 * TICKS_PER_S)
#define REKEY_TIMEOUT       (5 * TICKS_PER_S)
#define KEEPALIVE_TIMEOUT   (10 * TICKS_PER_S)
#define REKEY_AFTER_MESSAGES 0x1000000000000000ull

// addresses (the tunnel's and the PC's); WG_PEER_EP: where to send an initiation before the PC
// has been heard from
#define MY_TUN_IP    0x0A070002u       // 10.7.0.2
#define PEER_TUN_IP  0x0A070001u       // 10.7.0.1 (its allowed IPs: 10.7.0.1/32)
#define PEER_EP_IP   0xC0A80701u       // 192.168.7.1
#define PEER_EP_PORT 51820u
#define LISTEN_PORT  51820u
#define ECHO_PORT    7u
#define INFO_PORT    4000u             // inner UDP: the status line
#define HELLO_PORT   4001u             // inner UDP to the PC: hello and ticks

// gcc emits memset/memcpy for some struct copies and zeroed arrays; there is no libc
void *memset(void *d, int c, unsigned n) { uint8_t *p = d; while (n--) *p++ = (uint8_t)c; return d; }
void *memcpy(void *d, const void *s, unsigned n) { wg_cpy(d, s, n); return d; }

// ---------------------------------------------------------------- output
static void oc(char c) { putc_(c); uart_putc((uint8_t)c); }
static void os(const char *s) { while (*s) oc(*s++); }
static void ou(uint32_t v) {
    char b[11]; int i = 10; b[i] = 0;
    do { b[--i] = (char)('0' + v % 10); v /= 10; } while (v);
    os(&b[i]);
}
static void ohex(uint32_t v, int n) { for (int i = 4 * n - 4; i >= 0; i -= 4) oc("0123456789abcdef"[(v >> i) & 0xF]); }
static void ob64(const uint8_t *p, int n) {
    static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (int i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)p[i] << 16 | (i + 1 < n ? (uint32_t)p[i + 1] << 8 : 0) | (i + 2 < n ? p[i + 2] : 0);
        oc(T[v >> 18]); oc(T[(v >> 12) & 63]);
        oc(i + 1 < n ? T[(v >> 6) & 63] : '='); oc(i + 2 < n ? T[v & 63] : '=');
    }
}

// ---------------------------------------------------------------- time
static uint64_t now(void) {
    uint32_t hi, lo, hi2;
    do {
        __asm__ volatile ("csrr %0, mcycleh" : "=r"(hi));
        __asm__ volatile ("csrr %0, mcycle"  : "=r"(lo));
        __asm__ volatile ("csrr %0, mcycleh" : "=r"(hi2));
    } while (hi != hi2);
    return ((uint64_t)hi << 32) | lo;
}
static uint32_t secs(uint64_t t) { return (uint32_t)(t / TICKS_PER_S); }

// TAI64N (12 bytes, big-endian): 2^62 + 10 + seconds, then nanoseconds. Real seconds, not scaled
static void tai64n(uint8_t out[12]) {
    uint64_t t = now();
    uint64_t s = WG_TAI_BASE + t / CLK_HZ + 0x400000000000000Aull;
    uint32_t ns = (uint32_t)((t % CLK_HZ) * (1000000000ull / CLK_HZ));
    for (int i = 0; i < 8; i++) out[i] = (uint8_t)(s >> (56 - 8 * i));
    for (int i = 0; i < 4; i++) out[8 + i] = (uint8_t)(ns >> (24 - 8 * i));
}

// ---------------------------------------------------------------- random numbers
// A ChaCha20 generator keyed from a build-time seed, re-keyed with the cycle counter at every
// handshake and at every received datagram's arrival time. That counter is the only thing here
// that varies between boards and boots, and an attacker who watches the network can guess it
// closely: THIS IS NOT A SECURE RANDOM NUMBER SOURCE (guide 62 says what a real one needs). A
// guessed ephemeral key breaks the forward secrecy of the sessions it made.
#ifndef WG_SEED
#define WG_SEED 0x5EED5EEDu
#endif
static uint8_t rng_key[32];
static uint32_t rng_ctr;
static void rng_mix(uint32_t v) {
    uint8_t b[8];
    uint64_t t = now();
    wg_st32(b, v ^ (uint32_t)t); wg_st32(b + 4, (uint32_t)(t >> 32));
    wg_hash2(rng_key, rng_key, 32, b, 8);
}
static void rng_bytes(uint8_t *out, int n) {
    uint8_t blk[64], nonce[12] = {0};
    rng_mix(n);
    wg_chacha_block(blk, rng_key, rng_ctr++, nonce);
    wg_cpy(out, blk, n);
    wg_cpy(rng_key, blk + 32, 32);           // fast key erasure: the next key is never output
    wg_zero(blk, 64);
}

// ---------------------------------------------------------------- keys and handshake state
static const uint8_t CONSTRUCTION[] = "Noise_IKpsk2_25519_ChaChaPoly_BLAKE2s";
static const uint8_t IDENTIFIER[] = "WireGuard v1 zx2c4 Jason@zx2c4.com";
static const uint8_t LABEL_MAC1[] = "mac1----";
static const uint8_t BASE9[32] = {9};
static uint8_t C0[32];          // HASH(CONSTRUCTION)
static uint8_t H_resp[32];      // HASH(HASH(C0 || IDENTIFIER) || my public key): start as responder
static uint8_t H_init[32];      // the same with the peer's public key: start as initiator
static uint8_t ss[32];          // DH(my private key, the peer's public key), made once
static uint8_t mac1_mine[32], mac1_peer[32];
static uint8_t psk[32];         // no preshared key: zeros (WireGuard's default)
static uint8_t last_ts[12];     // the newest initiation timestamp accepted (replay protection)

// the handshake this board started (initiator), waiting for its response
static struct {
    int      active;
    uint8_t  c[32], h[32], e_priv[32];
    uint32_t idx;
    uint64_t sent, first;       // when the latest initiation went out, when the attempt began
} ini;

// what the engine's slots hold
static struct {
    int      used, initiator;
    uint64_t born;
    uint32_t rxn, ctr;          // packets received / send counter at the last look
} slot[4];
static int cur = -1, prev = -1, nxt = -1;
static uint64_t last_rx, last_tx;       // data in, data out (not counting keepalives we sent)
static uint32_t handshakes;
static uint8_t pend[64];                // a packet of ours that waits for a keypair
static uint32_t pend_len;

static void hs_mac1_send(uint8_t *msg, int len, uint32_t dip, uint32_t dport) {
    wg_mac(msg + len - 32, mac1_peer, msg, len - 32);
    for (int i = 0; i < 16; i++) msg[len - 16 + i] = 0;          // mac2: no cookie
    while (WG_STATUS & 2) ;
    for (int i = 0; i < len; i += 4) WG_MB_TX[i / 4] = wg_ld32(msg + i);
    WG_TXDIP = dip; WG_TXDPORT = dport;
    WG_CMD = 1u | ((uint32_t)len << 16);
    while (WG_STATUS & 2) ;
}

static int free_slot(void) {
    for (int s = 0; s < 4; s++) if (s != cur && s != prev && s != nxt) return s;
    return 0;
}
static void slot_kill(int s) {
    if (s < 0) return;
    WG_SLOT(s) = 0;
    for (int w = 0; w < 16; w++) WG_KEY(s, w) = 0;
    slot[s].used = 0;
}
static void slot_load(int s, uint32_t local, uint32_t remote, const uint8_t send[32], const uint8_t recv[32],
                      int initiator) {
    WG_SLOT(s) = 0;
    for (int w = 0; w < 8; w++) { WG_KEY(s, w) = wg_ld32(send + 4 * w); WG_KEY(s, 8 + w) = wg_ld32(recv + 4 * w); }
    WG_SLOT_LOCAL(s) = local;
    WG_SLOT_REMOTE(s) = remote;
    WG_SLOT(s) = 1u | 2u | (initiator ? 4u : 0u);    // valid, fresh counters; an initiator's is confirmed
    slot[s].used = 1; slot[s].initiator = initiator; slot[s].born = now();
    slot[s].rxn = 0; slot[s].ctr = 0;
}
// a fresh receiver index, different from every slot's (the engine finds a keypair by it)
static uint32_t new_index(void) {
    uint32_t idx;
    for (;;) {
        rng_bytes((uint8_t *)&idx, 4);
        int clash = 0;
        for (int s = 0; s < 4; s++) if (slot[s].used && WG_SLOT_LOCAL(s) == idx) clash = 1;
        if (!clash) return idx;
    }
}
static void set_send(int s) { WG_SEND = s < 0 ? 0 : 0x100u | (uint32_t)s; }

static void handshake_done(void) {
    handshakes++;
    uint32_t stop = (SWITCHES >> 8) & 0xFF;
    if (stop && handshakes >= stop) { os("wg: done\n"); SCRATCH = SIM_PASS; }
}

// a Diffie-Hellman result of all zeros means the other side sent a low-order point: refuse the
// handshake, as Linux and wireguard-go do (the paper, 5.4.2: no contributory behaviour otherwise)
static int dh_zero(const uint8_t d[32]) {
    uint8_t acc = 0;
    for (int i = 0; i < 32; i++) acc |= d[i];
    return acc == 0;
}

// an inner packet (or, len 0, a keepalive) out through the engine; 1 if it had no keypair
static int tx_inner(const uint8_t *p, uint32_t len) {
    while (WG_STATUS & 2) ;
    for (uint32_t i = 0; i < len; i += 4) WG_MB_TX[i / 4] = wg_ld32(p + i);
    WG_EVENTS = WG_EV_NOKEY;
    WG_CMD = 2u | (len << 16);
    while (WG_STATUS & 2) ;
    if (!(WG_EVENTS & WG_EV_NOKEY)) return 0;
    WG_EVENTS = WG_EV_NOKEY;
    return 1;
}

// ---- responder: message 1 in, message 2 out (the paper, 5.4.2 and 5.4.3)
static void on_initiation(const uint8_t *m, uint32_t sip, uint32_t sport) {
    uint64_t t0 = now();
    uint8_t mac[16], c[32], h[32], k[32], dh[32], peer[32], ts[12];
    wg_mac(mac, mac1_mine, m, 116);
    if (wg_neq(mac, m + 116, 16)) { os("wg: initiation: bad mac1\n"); return; }
    const uint8_t *e_i = m + 8;
    wg_cpy(c, C0, 32);
    wg_kdf(c, 0, 0, c, e_i, 32);
    wg_hash2(h, H_resp, 32, e_i, 32);
    wg_x25519(dh, WG_MY_PRIV, e_i);
    if (dh_zero(dh)) { os("wg: initiation: low-order ephemeral key\n"); return; }
    wg_kdf(c, k, 0, c, dh, 32);
    if (wg_aead_open(peer, k, 0, m + 40, 32, h, 32)) { os("wg: initiation: static doesn't open\n"); return; }
    wg_hash2(h, h, 32, m + 40, 48);
    if (wg_neq(peer, WG_PEER_PUB, 32)) { os("wg: initiation from an unknown key\n"); return; }
    wg_kdf(c, k, 0, c, ss, 32);
    if (wg_aead_open(ts, k, 0, m + 88, 12, h, 32)) { os("wg: initiation: timestamp doesn't open\n"); return; }
    wg_hash2(h, h, 32, m + 88, 28);
    int newer = 0;                                      // big-endian compare: ts > last_ts
    for (int i = 0; i < 12; i++) if (ts[i] != last_ts[i]) { newer = ts[i] > last_ts[i]; break; }
    if (!newer) { os("wg: initiation replayed (old timestamp)\n"); return; }
    wg_cpy(last_ts, ts, 12);

    // message 2
    uint8_t r[92], e_priv[32], tau[32], t_send[32], t_recv[32];
    uint32_t idx;
    rng_bytes(e_priv, 32);
    idx = new_index();
    wg_st32(r, 2);
    wg_st32(r + 4, idx);
    wg_cpy(r + 8, m + 4, 4);                            // receiver: the initiator's sender index
    wg_x25519(r + 12, e_priv, BASE9);
    wg_kdf(c, 0, 0, c, r + 12, 32);
    wg_hash2(h, h, 32, r + 12, 32);
    wg_x25519(dh, e_priv, e_i);
    wg_kdf(c, 0, 0, c, dh, 32);
    wg_x25519(dh, e_priv, WG_PEER_PUB);
    wg_kdf(c, 0, 0, c, dh, 32);
    wg_kdf(c, tau, k, c, psk, 32);
    wg_hash2(h, h, 32, tau, 32);
    wg_aead_seal(r + 44, k, 0, 0, 0, h, 32);
    wg_kdf(t_recv, t_send, 0, c, 0, 0);                 // the initiator's (send, receive)
    wg_zero(e_priv, 32); wg_zero(dh, 32); wg_zero(c, 32); wg_zero(k, 32);

    // the new keypair waits as "next" until the PC's first packet under it (key confirmation)
    if (nxt >= 0) slot_kill(nxt);
    int s = free_slot();
    slot_load(s, idx, wg_ld32(m + 4), t_send, t_recv, 0);
    wg_zero(t_send, 32); wg_zero(t_recv, 32);
    nxt = s;
    WG_NEXT = 0x100u | (uint32_t)s;
    WG_EPIP = sip; WG_EPPORT = sport;
    hs_mac1_send(r, 92, sip, sport);
    os("wg: handshake answered, keypair "); ohex(idx, 8); os(" in slot "); ou((uint32_t)s);
    os(", "); ou((uint32_t)(now() - t0)); os(" clocks\n");
}

// ---- initiator: message 1 out (5.4.2)
static void send_initiation(void) {
    uint8_t m[148], k[32], dh[32], ts[12];
    uint64_t t = now(), t0 = t;
    if (!ini.active) ini.first = t;
    ini.active = 1;
    ini.sent = t;
    rng_bytes(ini.e_priv, 32);
    ini.idx = new_index();
    wg_st32(m, 1);
    wg_st32(m + 4, ini.idx);
    wg_x25519(m + 8, ini.e_priv, BASE9);
    wg_cpy(ini.c, C0, 32);
    wg_kdf(ini.c, 0, 0, ini.c, m + 8, 32);
    wg_hash2(ini.h, H_init, 32, m + 8, 32);
    wg_x25519(dh, ini.e_priv, WG_PEER_PUB);
    wg_kdf(ini.c, k, 0, ini.c, dh, 32);
    wg_aead_seal(m + 40, k, 0, WG_MY_PUB, 32, ini.h, 32);
    wg_hash2(ini.h, ini.h, 32, m + 40, 48);
    wg_kdf(ini.c, k, 0, ini.c, ss, 32);
    tai64n(ts);
    wg_aead_seal(m + 88, k, 0, ts, 12, ini.h, 32);
    wg_hash2(ini.h, ini.h, 32, m + 88, 28);
    wg_zero(k, 32); wg_zero(dh, 32);
    uint32_t ep = WG_EPIP, port = WG_EPPORT;
    if (!ep) { ep = PEER_EP_IP; port = PEER_EP_PORT; }
    hs_mac1_send(m, 148, ep, port);
    os("wg: handshake initiation "); ohex(ini.idx, 8); os(", "); ou((uint32_t)(now() - t0)); os(" clocks\n");
}

// ---- initiator: message 2 in (5.4.3), keypair straight to current
static void on_response(const uint8_t *m, uint32_t sip, uint32_t sport) {
    uint64_t t0 = now();
    uint8_t mac[16], c[32], h[32], k[32], tau[32], dh[32], t_send[32], t_recv[32], nothing[1];
    wg_mac(mac, mac1_mine, m, 60);
    if (wg_neq(mac, m + 60, 16)) { os("wg: response: bad mac1\n"); return; }
    if (!ini.active || wg_ld32(m + 8) != ini.idx) { os("wg: response to no initiation of ours\n"); return; }
    wg_cpy(c, ini.c, 32); wg_cpy(h, ini.h, 32);
    const uint8_t *e_r = m + 12;
    wg_kdf(c, 0, 0, c, e_r, 32);
    wg_hash2(h, h, 32, e_r, 32);
    wg_x25519(dh, ini.e_priv, e_r);
    if (dh_zero(dh)) { os("wg: response: low-order ephemeral key\n"); return; }
    wg_kdf(c, 0, 0, c, dh, 32);
    wg_x25519(dh, WG_MY_PRIV, e_r);
    wg_kdf(c, 0, 0, c, dh, 32);
    wg_kdf(c, tau, k, c, psk, 32);
    wg_hash2(h, h, 32, tau, 32);
    if (wg_aead_open(nothing, k, 0, m + 44, 0, h, 32)) { os("wg: response doesn't open\n"); return; }
    wg_kdf(t_send, t_recv, 0, c, 0, 0);
    wg_zero(ini.e_priv, 32); wg_zero(dh, 32); wg_zero(c, 32); wg_zero(k, 32);
    ini.active = 0;
    // new keypair: current at once; the old current becomes previous; any next is dropped
    if (nxt >= 0) { slot_kill(nxt); nxt = -1; WG_NEXT = 0; }
    if (prev >= 0) slot_kill(prev);
    int s = free_slot();
    slot_load(s, ini.idx, wg_ld32(m + 4), t_send, t_recv, 1);
    wg_zero(t_send, 32); wg_zero(t_recv, 32);
    prev = cur;
    cur = s;
    set_send(s);
    WG_EPIP = sip; WG_EPPORT = sport;
    os("wg: handshake complete (we started it), keypair "); ohex(ini.idx, 8); os(" in slot "); ou((uint32_t)s);
    os(", "); ou((uint32_t)(now() - t0)); os(" clocks\n");
    // something to confirm the keypair with: the packet that was waiting, or a keepalive
    tx_inner(pend, pend_len);
    pend_len = 0;
    handshake_done();
}

// ---- an inner packet for the CPU: UDP to INFO_PORT gets a status line
static void on_inner(const uint8_t *p, uint32_t len) {
    // a plain 20-byte header, not a fragment (the ports below are at fixed offsets)
    if (len < 28 || p[0] != 0x45 || p[9] != 17 || ((p[6] & 0x3F) | p[7])) return;
    uint32_t dport = (uint32_t)p[22] << 8 | p[23];
    if (dport != INFO_PORT) return;
    // the reply: IP + UDP headers, then text
    static uint8_t r[256 + 4];
    char *t = (char *)r + 28;
    int n = 0;
    static const char *names[WS_N] = {"rx", "ok", "auth", "replay", "bad", "hs", "hsdrop", "tx",
                                      "nokey", "indrop", "cpu", "echo", "keepalive", "cpudrop", "toobig"};
    for (int i = 0; i < WS_N; i++) {
        const char *s = names[i];
        while (*s) t[n++] = *s++;
        t[n++] = '=';
        uint32_t v = WG_STAT(i), d = 1;
        while (v / d >= 10) d *= 10;
        for (; d; d /= 10) t[n++] = (char)('0' + v / d % 10);
        t[n++] = ' ';
    }
    t[n - 1] = '\n';
    uint32_t ulen = 8 + (uint32_t)n, tot = 20 + ulen;
    r[0] = 0x45; r[1] = 0; r[2] = (uint8_t)(tot >> 8); r[3] = (uint8_t)tot;
    r[4] = r[5] = 0; r[6] = 0x40; r[7] = 0; r[8] = 64; r[9] = 17; r[10] = r[11] = 0;
    for (int i = 0; i < 4; i++) { r[12 + i] = p[16 + i]; r[16 + i] = p[12 + i]; }
    uint32_t sum = 0;
    for (int i = 0; i < 20; i += 2) sum += (uint32_t)r[i] << 8 | r[i + 1];
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    r[10] = (uint8_t)(~sum >> 8); r[11] = (uint8_t)~sum;
    r[20] = p[22]; r[21] = p[23]; r[22] = p[20]; r[23] = p[21];          // ports swapped
    r[24] = (uint8_t)(ulen >> 8); r[25] = (uint8_t)ulen; r[26] = r[27] = 0;   // no UDP checksum
    tx_inner(r, tot);
}

// ---- a datagram of our own to the PC (hello, ticks): an inner UDP packet through the engine
static void send_udp(const char *text) {
    static uint8_t r[64];
    int n = 0;
    while (text[n] && n < 32) { r[28 + n] = (uint8_t)text[n]; n++; }
    uint32_t ulen = 8 + (uint32_t)n, tot = 20 + ulen;
    uint8_t h[20] = {0x45, 0, (uint8_t)(tot >> 8), (uint8_t)tot, 0, 0, 0x40, 0, 64, 17, 0, 0,
                     10, 7, 0, 2, 10, 7, 0, 1};
    uint32_t sum = 0;
    for (int i = 0; i < 20; i += 2) sum += (uint32_t)h[i] << 8 | h[i + 1];
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    h[10] = (uint8_t)(~sum >> 8); h[11] = (uint8_t)~sum;
    wg_cpy(r, h, 20);
    r[20] = HELLO_PORT >> 8; r[21] = HELLO_PORT & 0xFF; r[22] = HELLO_PORT >> 8; r[23] = HELLO_PORT & 0xFF;
    r[24] = (uint8_t)(ulen >> 8); r[25] = (uint8_t)ulen; r[26] = r[27] = 0;
    if (tx_inner(r, tot)) {                 // no keypair: start a handshake, send it afterwards
        wg_cpy(pend, r, tot);
        pend_len = tot;
        if (!ini.active) send_initiation();
    }
}

// ---- the timers (the paper, 6.1-6.5), polled
static void timers(void) {
    uint64_t t = now();
    // which slots saw traffic since the last look
    for (int s = 0; s < 4; s++) {
        if (!slot[s].used) continue;
        uint32_t rxn = WG_SLOT_RXN(s), ctr = WG_SLOT_CTR(s);
        if (rxn != slot[s].rxn) { slot[s].rxn = rxn; last_rx = t; }
        if (ctr != slot[s].ctr) { slot[s].ctr = ctr; last_tx = t; }
        // REJECT_AFTER_TIME: never use a keypair older than 180 s, either way
        if (t - slot[s].born >= REJECT_AFTER_TIME) {
            os("wg: keypair in slot "); ou((uint32_t)s); os(" expired\n");
            if (s == cur) { cur = -1; set_send(-1); }
            if (s == prev) prev = -1;
            if (s == nxt) { nxt = -1; WG_NEXT = 0; }
            slot_kill(s);
        }
    }
    // initiator: rekey a keypair we started once it is REKEY_AFTER_TIME old and we send on it,
    // or near its end once data still comes in (6.2)
    if (cur >= 0 && slot[cur].initiator && !ini.active) {
        uint64_t age = t - slot[cur].born;
        uint64_t ctr = ((uint64_t)WG_SLOT_CTRH(cur) << 32) | WG_SLOT_CTR(cur);
        if ((age >= REKEY_AFTER_TIME && last_tx > slot[cur].born + REKEY_AFTER_TIME) ||
            ctr >= REKEY_AFTER_MESSAGES ||
            (age >= REJECT_AFTER_TIME - KEEPALIVE_TIMEOUT - REKEY_TIMEOUT && last_rx > t - KEEPALIVE_TIMEOUT)) {
            os("wg: rekey (keypair "); ou(secs(age)); os(" s old)\n");
            send_initiation();
        }
    }
    // (an initiation just sent stamped itself later than t: read the clock again, or the
    // differences below go negative and wrap)
    t = now();
    // retry an unanswered initiation every REKEY_TIMEOUT (+ up to 1/3 s jitter), give up after
    // REKEY_ATTEMPT_TIME
    if (ini.active && t - ini.sent >= REKEY_TIMEOUT + (rng_ctr % 3) * TICKS_PER_S / 9) {
        if (t - ini.first >= REKEY_ATTEMPT_TIME) {
            os("wg: no answer, giving up\n");
            ini.active = 0; wg_zero(ini.e_priv, 32); pend_len = 0;
        } else {
            send_initiation();
        }
    }
    // passive keepalive: data came in, nothing went out for KEEPALIVE_TIMEOUT
    if (cur >= 0 && last_rx > last_tx && t - last_rx >= KEEPALIVE_TIMEOUT && !(WG_STATUS & 2)) {
        WG_CMD = 2u;
        last_tx = t;
    }
}

static void self_test(void) {
    // X25519 engine: RFC 7748 6.1 (our own public key from our private key also checks it)
    uint8_t pub[32];
    wg_x25519(pub, WG_MY_PRIV, BASE9);
    if (wg_neq(pub, WG_MY_PUB, 32)) { os("wg: X25519 SELF-TEST FAILED\n"); SCRATCH = SIM_FAIL; for (;;) ; }
    // BLAKE2s("abc")
    static const uint8_t abc_h[4] = {0x50, 0x8c, 0x5e, 0x8c};
    uint8_t h[32];
    wg_hash2(h, (const uint8_t *)"abc", 3, 0, 0);
    if (wg_neq(h, abc_h, 4)) { os("wg: BLAKE2s SELF-TEST FAILED\n"); SCRATCH = SIM_FAIL; for (;;) ; }
}

int main(void) {
    UART_IRQ_EN = 0;
    os("\nwg: WireGuard endpoint (TEST KEYS ONLY, weak random numbers)\n");
    if (WG_ID != 0x31304757u) { os("wg: no WireGuard unit in slot 8\n"); SCRATCH = SIM_FAIL; for (;;) ; }
    self_test();
    wg_hash2(C0, CONSTRUCTION, sizeof CONSTRUCTION - 1, 0, 0);
    uint8_t h0[32];
    wg_hash2(h0, C0, 32, IDENTIFIER, sizeof IDENTIFIER - 1);
    wg_hash2(H_resp, h0, 32, WG_MY_PUB, 32);
    wg_hash2(H_init, h0, 32, WG_PEER_PUB, 32);
    wg_hash2(mac1_mine, LABEL_MAC1, 8, WG_MY_PUB, 32);
    wg_hash2(mac1_peer, LABEL_MAC1, 8, WG_PEER_PUB, 32);
    wg_x25519(ss, WG_MY_PRIV, WG_PEER_PUB);
    { uint32_t seed = WG_SEED; wg_hash2(rng_key, (uint8_t *)&seed, 4, ss, 32); }
    rng_mix(0);
    os("wg: public key "); ob64(WG_MY_PUB, 32); oc('\n');
    os("wg: tunnel 10.7.0.2, peer 10.7.0.1/32, listening on UDP 51820\n");

    WG_MYIP = MY_TUN_IP;
    WG_ALNET = PEER_TUN_IP;
    WG_ALMASK = 0xFFFFFFFFu;
    WG_PORTS = LISTEN_PORT | (ECHO_PORT << 16);
    WG_SEND = 0; WG_NEXT = 0;
    WG_EVENTS = 0xFF;
    WG_CTRL = 1;

    uint32_t sw = SWITCHES;
    if (sw & 1) send_udp("hello from the board\n");
    uint64_t next_tick = now() + 2 * TICKS_PER_S;
    for (;;) {
        uint32_t ev = WG_EVENTS;
        if (ev) WG_EVENTS = ev;
        if (ev & WG_EV_CONFIRM) {
            // the PC's first packet under the next keypair: it is current now (the engine
            // switched); the old current becomes previous
            int s = (int)(WG_SEND & 3);
            if (prev >= 0 && prev != s) slot_kill(prev);
            prev = (cur != s) ? cur : -1;
            cur = s;
            nxt = -1;
            os("wg: keypair in slot "); ou((uint32_t)s); os(" confirmed\n");
            handshake_done();
        }
        if (WG_STATUS & 1) {
            uint32_t info = WG_MRINFO, len = info & 0x7FF;
            static uint8_t m[2048];
            for (uint32_t i = 0; i < len; i += 4) wg_st32(m + i, WG_MB_RX[i / 4]);
            uint32_t sip = WG_MRSIP, sport = WG_MRSPORT;
            WG_RXDONE = 1;
            rng_mix(sip ^ sport);
            if (info & 0x10000) on_inner(m, len);
            else if (len == 148 && wg_ld32(m) == 1) on_initiation(m, sip, sport);
            else if (len == 92 && wg_ld32(m) == 2) on_response(m, sip, sport);
            else if (len == 64 && wg_ld32(m) == 3) os("wg: cookie reply ignored (the board never sends under load)\n");
            else os("wg: malformed handshake message dropped\n");
        }
        if ((ev & WG_EV_NOKEY) && !ini.active && cur < 0) send_initiation();
        timers();
        if ((sw & 2) && now() >= next_tick) {
            next_tick += 2 * TICKS_PER_S;
            send_udp("tick\n");
        }
    }
}
