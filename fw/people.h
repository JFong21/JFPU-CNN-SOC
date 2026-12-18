// People counting reports and commands over Ethernet, included by fw/detect.c after its
// Ethernet helpers. The counter itself (tracks, line, totals) is fw/counter.h, run on every
// frame's boxes by overlay() in fw/smartcam.h, whatever the frame came from.
//
// Reports: one JSON object per UDP datagram, from the board's port 5006 to the report host
// (default 192.168.7.1:5006). Never pixels. Every message has
//   "v":1  "dev":"jfcam-XXXX" (last two MAC bytes)  "t": type  "seq": per message, from 0
//   cross   a track crossed the line: "frame", "id", "dir":"in"|"out", "in", "out", "occ"
//   status  every 5 s (the 'CP' period) to the report host, and in reply to every command:
//           "up" (s), "frames", "fps_x10" (frames in the last 10 s), "people", "tracks", "in",
//           "out", "occ", "src":"cam"|"eth"|"uart"|"none", "line":[ax,ay,bx,by], "zone",
//           "alarm", "selftest"
//   error   a command it couldn't use: "code" 1 unknown, 2 too short
// A reply to a command goes to the command's sender and carries "re": the command ("CQ", "CL",
// ...). Replies don't advance "seq", so a gap in a report host's seq always means lost reports.
// The report host's MAC is learned from any ARP or IPv4 packet it sends. Until then the board
// sends an ARP request for it (at most once a second, only when it has something to report),
// and sends the report itself to the broadcast MAC, unicast IP, so nothing is held back.
// Anyone on the LAN can send these commands: there's no authentication.
// Everything here goes back to its default at reset (people_start): .data isn't reloaded.
//
// Commands: UDP to the board's port 5006, payload (multi-byte fields little-endian):
//   'C' 'Q'                     status, now
//   'C' 'L' ax ay bx by         the counting line in frame pixels (160x120); A == B turns it off
//   'C' 'R'                     zero the in/out totals
//   'C' 'H' port(u16)           the sender becomes the report host, at port (0: its own port)
//   'C' 'P' ms(u32)             status period in ms, 0 = off (at most 3,600,000)
// Every command is answered with a status (or an error) to the sender.
#pragma once

#define CNT_PORT  5006
#ifndef CLK_HZ
#define CLK_HZ    100000000u                   // the build's clock (scripts/build.tcl -clk_mhz)
#endif
#define CLK_PER_MS (CLK_HZ / 1000u)

static uint8_t  rep_ip[4], rep_mac[6];
static uint16_t rep_port;
static uint32_t rep_mac_ok, arp_at;           // arp_at: up_s + 1 of the last ARP request, 0 = none
static uint32_t msg_seq, up_s, ms_acc, ms_in_s, last_cyc, fps_x10, fps_frames, fps_s;
static uint32_t status_ms, status_elapsed;

// ---- UDP out ---------------------------------------------------------------------------------
// The IPv4/UDP headers in front of a payload already in TX_RAM[42..], then send. The caller has
// waited out TX_BUSY before writing the payload.
static void udp_send(const uint8_t *mac, const uint8_t *ip, uint32_t sport, uint32_t dport, uint32_t payload) {
    uint8_t h[42];
    uint32_t udp = 8 + payload, iplen = 20 + udp;
    static const uint8_t iph[12] = {0x45, 0, 0, 0, 0, 0, 0x40, 0, 64, 17, 0, 0};
    for (int i = 0; i < 6; i++) { h[i] = mac[i]; h[6 + i] = my_mac[i]; }
    h[12] = 0x08; h[13] = 0x00;
    for (int i = 0; i < 12; i++) h[14 + i] = iph[i];
    h[16] = (uint8_t)(iplen >> 8); h[17] = (uint8_t)iplen;
    for (int i = 0; i < 4; i++) { h[26 + i] = my_ip[i]; h[30 + i] = ip[i]; }
    uint32_t sum = 0;
    for (int i = 14; i < 34; i += 2) sum += (uint32_t)h[i] << 8 | h[i + 1];
    sum = (sum & 0xFFFF) + (sum >> 16);
    sum = (sum & 0xFFFF) + (sum >> 16);
    h[24] = (uint8_t)(~sum >> 8); h[25] = (uint8_t)~sum;
    h[34] = (uint8_t)(sport >> 8); h[35] = (uint8_t)sport;
    h[36] = (uint8_t)(dport >> 8); h[37] = (uint8_t)dport;
    h[38] = (uint8_t)(udp >> 8); h[39] = (uint8_t)udp;
    h[40] = 0; h[41] = 0;                       // UDP checksum is optional in IPv4
    for (int i = 0; i < 42; i++) TX_RAM[i] = h[i];
    tx_start(14 + iplen);
}

// ---- JSON into TX_RAM -------------------------------------------------------------------------
static uint32_t jp;
static void jc(char c) { TX_RAM[jp++] = (uint8_t)c; }
static void js(const char *s) { while (*s) jc(*s++); }
static void jd(uint32_t v) {
    char b[10];
    int n = 0;
    do { b[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) jc(b[--n]);
}
static void jhex(uint32_t v) { jc("0123456789abcdef"[(v >> 4) & 15]); jc("0123456789abcdef"[v & 15]); }
static void jkey(const char *k) { jc(','); jc('"'); js(k); js("\":"); }
static void jnum(const char *k, uint32_t v) { jkey(k); jd(v); }
static void jstr(const char *k, const char *v) { jkey(k); jc('"'); js(v); jc('"'); }
static void jbool(const char *k, uint32_t v) { jkey(k); js(v ? "true" : "false"); }

// re: the command this replies to, or 0 for a report (which advances seq)
static void msg_begin(const char *type, const char *re) {
    while (ETH_STATUS & ST_TX_BUSY) ;           // TX RAM is being sent from
    jp = 42;
    js("{\"v\":1,\"dev\":\"jfcam-"); jhex(my_mac[4]); jhex(my_mac[5]); jc('"');
    jstr("t", type);
    jnum("seq", re ? msg_seq : msg_seq++);
    if (re && *re) jstr("re", re);
}
static void msg_end(const uint8_t *mac, const uint8_t *ip, uint32_t port) {
    jc('}');
    udp_send(mac, ip, CNT_PORT, port, jp - 42);
}

static void counts(void) {
    jnum("in", cnt.n_in); jnum("out", cnt.n_out); jnum("occ", counter_occupancy(&cnt));
}

static void send_status(const uint8_t *mac, const uint8_t *ip, uint32_t port, const char *re) {
    msg_begin("status", re);
    jnum("up", up_s); jnum("frames", frames); jnum("fps_x10", fps_x10);
    jnum("people", n_people); jnum("tracks", counter_tracks(&cnt));
    counts();
    jstr("src", frame_src);
    jkey("line"); jc('['); jd(cnt.ax); jc(','); jd(cnt.ay); jc(','); jd(cnt.bx); jc(','); jd(cnt.by); jc(']');
    jnum("zone", zone); jbool("alarm", alarm); jbool("selftest", selftest_ok);
    msg_end(mac, ip, port);
}

static void send_error(const uint8_t *mac, const uint8_t *ip, uint32_t port, uint32_t code) {
    msg_begin("error", "");
    jnum("code", code);
    msg_end(mac, ip, port);
}

// Before a report: if the report host's MAC isn't known, ask for it (once a second at most)
static void report_arp(void) {
    if (rep_mac_ok || arp_at == up_s + 1) return;
    arp_at = up_s + 1;
    uint8_t h[42];
    static const uint8_t arp[8] = {0, 1, 8, 0, 6, 4, 0, 1};    // Ethernet, IPv4, request
    for (int i = 0; i < 6; i++) { h[i] = 0xFF; h[6 + i] = my_mac[i]; h[22 + i] = my_mac[i]; h[32 + i] = 0; }
    h[12] = 0x08; h[13] = 0x06;
    for (int i = 0; i < 8; i++) h[14 + i] = arp[i];
    for (int i = 0; i < 4; i++) { h[28 + i] = my_ip[i]; h[38 + i] = rep_ip[i]; }
    while (ETH_STATUS & ST_TX_BUSY) ;
    for (int i = 0; i < 42; i++) TX_RAM[i] = h[i];
    tx_start(42);
}

// smartcam.h's overlay() calls this with every frame's boxes
static void people_frame(const box_t *b, int n) {
    counter_update(&cnt, b, n);
    for (uint32_t i = 0; i < cnt.n_ev; i++) {
        report_arp();
        msg_begin("cross", 0);
        jnum("frame", frames); jnum("id", cnt.ev[i].id);
        jstr("dir", cnt.ev[i].dir == CNT_IN ? "in" : "out");
        counts();
        msg_end(rep_mac, rep_ip, rep_port);
    }
}

// ---- commands and MAC learning ---------------------------------------------------------------
static int ip_is(const volatile uint8_t *p, const uint8_t *ip) {
    for (int i = 0; i < 4; i++) if (rd8(p + i) != ip[i]) return 0;
    return 1;
}
static void learn_mac(const volatile uint8_t *mac) {
    for (int i = 0; i < 6; i++) rep_mac[i] = rd8(mac + i);
    rep_mac_ok = 1;
}

// the source addresses of a video frame (ETH_SRC: MAC, port, IP)
static void people_saw_frame_from(const volatile uint8_t *src) {
    if (ip_is(src + 8, rep_ip)) learn_mac(src);
}

// the frame held in the RX RAM (not video). ARP was answered already
static void people_rx(void) {
    volatile uint8_t *r = RX_RAM;
    uint32_t t0 = rd8(r + 12), t1 = rd8(r + 13);
    if (t0 == 0x08 && t1 == 0x06) {             // ARP from the report host: its MAC
        if (ip_is(r + 28, rep_ip)) learn_mac(r + 22);
        return;
    }
    if (t0 != 0x08 || t1 != 0x00 || rd8(r + 14) != 0x45) return;   // IPv4, no options
    if (ip_is(r + 26, rep_ip)) learn_mac(r + 6);
    if (rd8(r + 23) != 17 || !ip_is(r + 30, my_ip)) return;        // UDP to us
    if (rd8(r + 36) != (CNT_PORT >> 8) || rd8(r + 37) != (CNT_PORT & 0xFF)) return;
    uint32_t len = (uint32_t)rd8(r + 38) << 8 | rd8(r + 39);
    uint32_t n = len >= 8 ? len - 8 : 0;
    // the sender: MAC, IP, port
    uint8_t smac[6], sip[4];
    for (int i = 0; i < 6; i++) smac[i] = rd8(r + 6 + i);
    for (int i = 0; i < 4; i++) sip[i] = rd8(r + 26 + i);
    uint32_t sport = (uint32_t)rd8(r + 34) << 8 | rd8(r + 35);
    const volatile uint8_t *p = r + 42;
    uint8_t c0 = n > 0 ? rd8(p) : 0, c1 = n > 1 ? rd8(p + 1) : 0;
    if (n == 0 || (c0 == 'C' && n < 2)) { send_error(smac, sip, sport, 2); return; }
    if (c0 != 'C') { send_error(smac, sip, sport, 1); return; }
    if (c1 == 'Q') {
    } else if (c1 == 'L') {
        if (n < 6) { send_error(smac, sip, sport, 2); return; }
        set_line(rd8(p + 2), rd8(p + 3), rd8(p + 4), rd8(p + 5));
    } else if (c1 == 'R') {
        counter_reset_counts(&cnt);
    } else if (c1 == 'H') {
        if (n < 4) { send_error(smac, sip, sport, 2); return; }
        uint32_t port = rd8(p + 2) | (uint32_t)rd8(p + 3) << 8;
        for (int i = 0; i < 4; i++) rep_ip[i] = sip[i];
        for (int i = 0; i < 6; i++) rep_mac[i] = smac[i];
        rep_mac_ok = 1;
        rep_port = (uint16_t)(port ? port : sport);
    } else if (c1 == 'P') {
        if (n < 6) { send_error(smac, sip, sport, 2); return; }
        uint32_t ms = rd8(p + 2) | (uint32_t)rd8(p + 3) << 8 | (uint32_t)rd8(p + 4) << 16 | (uint32_t)rd8(p + 5) << 24;
        status_ms = ms > 3600000u ? 3600000u : ms;
        status_elapsed = 0;
    } else {
        send_error(smac, sip, sport, 1);
        return;
    }
    char re[3] = {'C', (char)c1, 0};
    send_status(smac, sip, sport, re);
}

// ---- time --------------------------------------------------------------------------------------
// From the main loop. CYCLES wraps every 43 s at 100 MHz, so time is kept in whole milliseconds
// from its differences; nothing in the loop blocks that long.
static void people_poll(void) {
    uint32_t now = CYCLES, d = now - last_cyc, due = 0;
    last_cyc = now;
    ms_acc += d;
    while (ms_acc >= CLK_PER_MS) {
        ms_acc -= CLK_PER_MS;
        if (++ms_in_s == 1000) {
            ms_in_s = 0;
            up_s++;
            if (++fps_s == 10) { fps_s = 0; fps_x10 = frames - fps_frames; fps_frames = frames; }
        }
        if (status_ms && ++status_elapsed >= status_ms) { status_elapsed = 0; due = 1; }
    }
    if (due) { report_arp(); send_status(rep_mac, rep_ip, rep_port, 0); }
}

static void people_start(void) {
    static const uint8_t ip0[4] = {192, 168, 7, 1};
    for (int i = 0; i < 4; i++) rep_ip[i] = ip0[i];
    for (int i = 0; i < 6; i++) rep_mac[i] = 0xFF;
    rep_mac_ok = arp_at = 0;
    rep_port = CNT_PORT;
    status_ms = 5000;
    msg_seq = up_s = ms_acc = ms_in_s = status_elapsed = fps_x10 = fps_frames = fps_s = 0;
    frame_src = "none";
    counter_init(&cnt);
    last_cyc = CYCLES;
}
