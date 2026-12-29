// The testbench's models of what sits on the SoC's pins, shared by sim/tb_soc.cpp (the SoC
// model) and sim/tb_xv6_board.cpp (the xv6 board top, guide 67): the VGA grabber, the PC's UART,
// the PC on the Ethernet side (UDP control or a Linux TAP device), the MDIO PHY registers, a PDM
// microphone.
#pragma once
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <algorithm>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <string>
#include <vector>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/if_tun.h>

// VGA frames off the pins (+vga=DIR)
struct VgaGrab {
    std::string dir;
    bool on = false, act = false;
    int prev_sof = 0, n = 0;
    unsigned long long t0 = 0;
    std::vector<uint8_t> img = std::vector<uint8_t>(640 * 480 * 3);
    void tick(unsigned long long cyc, int sof, int r, int g, int b) {
        if (!on) return;
        if (sof && !prev_sof) { act = true; t0 = cyc; }
        prev_sof = sof;
        if (!act || ((cyc - t0) & 3)) return;
        unsigned long long p = (cyc - t0) >> 2;
        unsigned x = p % 800, y = (unsigned)(p / 800);
        if (y < 480 && x < 640) {
            uint8_t *q = &img[(y * 640 + x) * 3];
            q[0] = (uint8_t)(r * 17); q[1] = (uint8_t)(g * 17); q[2] = (uint8_t)(b * 17);
        }
        if (y == 479 && x == 639) {
            char name[64];
            snprintf(name, sizeof name, "/frame%03d.ppm", n++);
            FILE *f = fopen((dir + name).c_str(), "wb");
            if (f) { fprintf(f, "P6\n640 480\n255\n"); fwrite(img.data(), 1, img.size(), f); fclose(f); }
            act = false;
        }
    }
};

// bit-level 8N1 UART on the other end of the SoC's uart_rxd / uart_txd
struct UartModel {
    int div = 16;
    int fd = -1;
    bool loop = false;
    // towards the SoC
    std::deque<uint8_t> q;
    int tx_bit = -1, tx_cnt = 0;
    uint16_t tx_frame = 0;
    // from the SoC
    int rx_bit = -1, rx_cnt = 0;
    uint8_t rx_sh = 0;
    int last = 1;
    unsigned long long poll = 0;

    int line_to_soc() const {
        if (tx_bit < 0) return 1;
        return (tx_frame >> tx_bit) & 1;
    }
    void tick(int txd) {
        // feed bytes from the pty or TCP client
        if (lfd >= 0 && fd < 0 && (++poll & 4095) == 0) {
            fd = accept(lfd, nullptr, nullptr);
            if (fd >= 0) fcntl(fd, F_SETFL, O_NONBLOCK);
        }
        if (fd >= 0 && q.empty() && tx_bit < 0 && (++poll & 255) == 0) {
            uint8_t buf[256];
            ssize_t n = read(fd, buf, sizeof buf);
            for (ssize_t i = 0; i < n; i++) q.push_back(buf[i]);
            if (n == 0 && lfd >= 0) { close(fd); fd = -1; }       // the host went away
        }
        if (tx_bit < 0) {
            if (!q.empty()) {
                tx_frame = (uint16_t)(0x200 | (q.front() << 1));   // start 0, data, stop 1
                q.pop_front();
                tx_bit = 0; tx_cnt = div;
            }
        } else if (--tx_cnt == 0) {
            tx_cnt = div;
            if (++tx_bit == 10) tx_bit = -1;
        }
        // receive what the SoC sends
        if (rx_bit < 0) {
            if (last == 1 && txd == 0) { rx_bit = 0; rx_cnt = div / 2; }
        } else if (--rx_cnt == 0) {
            rx_cnt = div;
            if (rx_bit >= 1 && rx_bit <= 8) rx_sh = (uint8_t)((rx_sh >> 1) | (txd << 7));
            if (rx_bit == 9) {
                if (fd >= 0) { ssize_t w = lfd >= 0 ? send(fd, &rx_sh, 1, MSG_NOSIGNAL) : write(fd, &rx_sh, 1); (void)w; }
                if (loop) q.push_back(rx_sh);
                rx_bit = -1;
            } else {
                rx_bit++;
            }
        }
        last = txd;
    }
    void open_pty() {
        fd = posix_openpt(O_RDWR | O_NOCTTY);
        grantpt(fd);
        unlockpt(fd);
        struct termios t;
        int s = open(ptsname(fd), O_RDWR | O_NOCTTY);   // keep the slave open so reads don't EIO
        tcgetattr(s, &t);
        cfmakeraw(&t);
        tcsetattr(s, TCSANOW, &t);
        fcntl(fd, F_SETFL, O_NONBLOCK);
        printf("UART pty: %s\n", ptsname(fd));
        fflush(stdout);
    }
    int lfd = -1;
    void open_tcp(int port) {
        lfd = socket(AF_INET, SOCK_STREAM, 0);
        int one = 1;
        setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        sockaddr_in a{};
        a.sin_family = AF_INET; a.sin_port = htons(port); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(lfd, (sockaddr *)&a, sizeof a) || listen(lfd, 1)) { perror("tcp"); exit(2); }
        fcntl(lfd, F_SETFL, O_NONBLOCK);
        printf("UART tcp: %d\n", port);
        fflush(stdout);
    }
};

static uint32_t crc32(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
    }
    return ~c;
}

// A PC on the RMII side, bridged to UDP on 127.0.0.1. A datagram from a host program becomes
// an IPv4/UDP packet from 192.168.7.1:<its port> to the board's port 5005; the board's UDP
// replies to 192.168.7.1 go back to 127.0.0.1:<their port>, if they're sent to the PC's MAC
// (11:22:33:44:55:66); to any other MAC they come to the controller as RAW!, so a test can see
// where a frame was addressed. Datagrams starting with a 4 byte
// tag instead control the testbench and come back to the last controller:
//   RAW! frame    send a raw Ethernet frame (destination MAC on, no FCS: it's added here)
//   BAD! frame    the same with a broken FCS
//   RST!          pulse the SoC's reset       BTN! mask u8, cycles u32   hold buttons
//   SW!! u16      set the switches            GET! -> "ST" leds u16, 8 digit segments, cycle u64
//   END!          end the simulation, pass
// Every other frame the board sends goes to the controller as "RAW!" + frame; "ERR!" + text
// reports a frame with bad framing or FCS.
struct EthModel {
    int fd = -1;
    sockaddr_in ctl{};                          // the last controller
    bool have_ctl = false;
    std::deque<uint8_t> rxq;                    // dibits towards the SoC, bit 2 = CRS_DV
    std::vector<uint8_t> txd;                   // dibits from the SoC
    bool tx_on = false;
    int rst = 0, btn = 0, btn_hold = 0, sw = -1;
    bool end = false;
    uint64_t poll = 0;

    void open(int port) {
        fd = socket(AF_INET, SOCK_DGRAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET; a.sin_port = htons(port); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(fd, (sockaddr *)&a, sizeof a)) { perror("udp"); exit(2); }
        int big = 1 << 22;
        setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &big, sizeof big);
        fcntl(fd, F_SETFL, O_NONBLOCK);
        printf("ETH udp: %d\n", port);
        fflush(stdout);
    }
    void reply(const std::string &s) {
        if (have_ctl) sendto(fd, s.data(), s.size(), 0, (sockaddr *)&ctl, sizeof ctl);
    }
    void queue_frame(std::vector<uint8_t> f, bool bad, bool pad = true, size_t cut = 0) {
        while (pad && f.size() < 60) f.push_back(0);
        uint32_t c = crc32(f.data(), f.size()) ^ (bad ? 1u : 0u);
        for (int i = 0; i < 4; i++) f.push_back((uint8_t)(c >> (8 * i)));
        if (cut && cut < f.size()) f.resize(cut);
        std::vector<uint8_t> w(7, 0x55);
        w.push_back(0xD5);
        w.insert(w.end(), f.begin(), f.end());
        for (uint8_t b : w)
            for (int i = 0; i < 4; i++) rxq.push_back(4 | ((b >> (2 * i)) & 3));
        for (int i = 0; i < 48; i++) rxq.push_back(0);                 // interframe gap
    }
    void udp_to_board(const uint8_t *p, size_t n, uint16_t sport) {
        static const uint8_t hdr[14] = {0x02, 0x4A, 0x46, 0x50, 0x55, 0x01, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 8, 0};
        std::vector<uint8_t> f(hdr, hdr + 14);
        size_t ul = 8 + n, il = 20 + ul;
        uint8_t ip[20] = {0x45, 0, (uint8_t)(il >> 8), (uint8_t)il, 0, 0, 0x40, 0, 64, 17, 0, 0,
                          192, 168, 7, 1, 192, 168, 7, 2};
        uint32_t s = 0;
        for (int i = 0; i < 20; i += 2) s += ip[i] << 8 | ip[i + 1];
        while (s >> 16) s = (s & 0xFFFF) + (s >> 16);
        ip[10] = (uint8_t)(~s >> 8); ip[11] = (uint8_t)~s;
        f.insert(f.end(), ip, ip + 20);
        uint8_t u[8] = {(uint8_t)(sport >> 8), (uint8_t)sport, 0x13, 0x8D, (uint8_t)(ul >> 8), (uint8_t)ul, 0, 0};
        f.insert(f.end(), u, u + 8);
        f.insert(f.end(), p, p + n);
        queue_frame(f, false);
    }
    // +tap=NAME: a Linux TAP device on the pins
    int tap = -1;
    uint64_t tap_rx = 0, tap_tx = 0;
    void open_tap(const char *name) {
        tap = ::open("/dev/net/tun", O_RDWR | O_NONBLOCK);
        ifreq ifr{};
        ifr.ifr_flags = IFF_TAP | IFF_NO_PI;
        strncpy(ifr.ifr_name, name, IFNAMSIZ - 1);
        if (tap < 0 || ioctl(tap, TUNSETIFF, &ifr) < 0) { perror("tap"); exit(2); }
        printf("ETH tap: %s\n", name);
        fflush(stdout);
    }
    void tap_poll() {
        if (!rxq.empty() || (++poll & 1023)) return;
        uint8_t buf[4096];
        ssize_t n = read(tap, buf, sizeof buf);
        if (n < 14) return;
        tap_rx++;
        if (buf[12] == 0x88 && buf[13] == 0xB5 && n >= 18) {
            std::string tag((const char *)buf + 14, 4);
            if (tag == "RAW!") queue_frame(std::vector<uint8_t>(buf + 18, buf + n), false, false);
            else if (tag == "BAD!") queue_frame(std::vector<uint8_t>(buf + 18, buf + n), true);
            else if (tag == "CUT!" && n >= 20)
                queue_frame(std::vector<uint8_t>(buf + 20, buf + n), false, true, (size_t)(buf[18] << 8 | buf[19]));
            else if (tag == "RST!") rst = 5;        // the reset (the board testbench: CPU_RESETN)
            return;
        }
        queue_frame(std::vector<uint8_t>(buf, buf + n), false);
    }
    // only while nothing is queued, so a burst of datagrams goes out back to back in order
    void rx_poll() {
        if (tap >= 0) { tap_poll(); return; }
        if (fd < 0 || !rxq.empty() || (++poll & 1023)) return;
        uint8_t buf[2048];
        sockaddr_in from{};
        socklen_t fl = sizeof from;
        ssize_t n = recvfrom(fd, buf, sizeof buf, 0, (sockaddr *)&from, &fl);
        if (n <= 0) return;
        std::string tag(n >= 4 ? (const char *)buf : "", n >= 4 ? 4 : 0);
        if (tag == "RAW!" || tag == "BAD!") queue_frame(std::vector<uint8_t>(buf + 4, buf + n), tag == "BAD!");
        else if (tag == "RST!") rst = 5;
        else if (tag == "BTN!" && n >= 9) { btn = buf[4]; btn_hold = (int)(buf[5] | buf[6] << 8 | buf[7] << 16 | buf[8] << 24); }
        else if (tag == "SW!!" && n >= 6) sw = buf[4] | buf[5] << 8;
        else if (tag == "END!") end = true;
        else if (tag != "GET!") { udp_to_board(buf, n, ntohs(from.sin_port)); return; }
        ctl = from; have_ctl = true;
        if (tag == "GET!") get_pending = true;
    }
    bool get_pending = false;
    // dibits from the SoC, sampled on eth_clk's rising edge
    void tx_sample(int en, int d) {
        if (en) { txd.push_back((uint8_t)d); tx_on = true; return; }
        if (!tx_on) return;
        tx_on = false;
        std::vector<uint8_t> b;
        for (size_t i = 0; i + 3 < txd.size(); i += 4)
            b.push_back((uint8_t)(txd[i] | txd[i + 1] << 2 | txd[i + 2] << 4 | txd[i + 3] << 6));
        bool framing = txd.size() % 4 == 0 && b.size() >= 8 + 60 + 4 &&
                       std::vector<uint8_t>(b.begin(), b.begin() + 8) == std::vector<uint8_t>{0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0xD5};
        txd.clear();
        if (!framing) { printf("ETH TX bad framing (%zu bytes)\n", b.size()); reply("ERR!framing"); return; }
        std::vector<uint8_t> f(b.begin() + 8, b.end() - 4);
        uint32_t c = crc32(f.data(), f.size());
        uint32_t got = b[b.size() - 4] | b[b.size() - 3] << 8 | b[b.size() - 2] << 16 | (uint32_t)b[b.size() - 1] << 24;
        if (c != got) { printf("ETH TX bad FCS\n"); reply("ERR!fcs"); return; }
        if (tap >= 0) {
            tap_tx++;
            if (write(tap, f.data(), f.size()) < 0) perror("tap write");
            return;
        }
        // IPv4 UDP to the PC, at its MAC: deliver the payload to that port on this machine
        static const uint8_t pc_mac[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
        if (std::equal(pc_mac, pc_mac + 6, f.begin()) &&
            f[12] == 8 && f[13] == 0 && f[23] == 17 && f[30] == 192 && f[31] == 168 && f[32] == 7 && f[33] == 1) {
            size_t ul = f[38] << 8 | f[39];
            sockaddr_in to{};
            to.sin_family = AF_INET; to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            to.sin_port = htons((uint16_t)(f[36] << 8 | f[37]));
            if (ul >= 8 && 34 + ul <= f.size()) sendto(fd, f.data() + 42, ul - 8, 0, (sockaddr *)&to, sizeof to);
            else reply("ERR!udp length");
            return;
        }
        reply("RAW!" + std::string(f.begin(), f.end()));
    }
};

// IEEE 802.3 clause 22 PHY management, read only, at PHY address 1: what fw/detect.c's 'M'
// command bit-bangs through video_eth's PHY register. Register r reads as phy_reg(r); any other
// PHY address leaves the line to its pull-up (all ones). Sampled on MDC rising edges.
struct MdioModel {
    static uint16_t phy_reg(int r) { return (uint16_t)(0x7C0F ^ (r * 0x1111)); }
    int last_mdc = 0, ones = 0, hdr_n = -1, out_n = -1;
    uint32_t hdr = 0;
    uint16_t data = 0;
    int line = 1;                                  // towards the SoC
    void tick(int mdc, int mdio_o, int oe) {
        if (mdc && !last_mdc) {                    // rising edge
            if (out_n >= 0) {                      // turnaround, then data MSB first
                out_n++;
                if (out_n == 1)       line = 0;
                else if (out_n <= 17) line = (data >> (17 - out_n)) & 1;
                else                  { line = 1; out_n = -1; }
            } else if (oe) {
                int b = mdio_o & 1;
                if (hdr_n < 0) {
                    if (b) ones++;
                    else if (ones >= 32) { hdr_n = 1; hdr = 0; }   // the start bits' 0
                    else ones = 0;
                } else {
                    hdr = (hdr << 1) | b;
                    if (++hdr_n == 14) {           // 0 1 | op | phy | reg, the first 0 already in
                        int st = (hdr >> 12) & 1, op = (hdr >> 10) & 3;
                        int phy = (hdr >> 5) & 31, reg = hdr & 31;
                        if (st == 1 && op == 2 && phy == 1) { data = phy_reg(reg); out_n = 0; }
                        hdr_n = -1; ones = 0;
                    }
                }
            }
        }
        last_mdc = mdc;
    }
};

// a PDM mic (or two, one per clock half) on pdm_dat[0]
struct PdmModel {
    std::vector<uint8_t> d;
    size_t i = 0;
    int last_clk = 0;
    int dly[2] = {0, 0};          // pdm_clk two clocks ago: the mic answers 20 ns after an edge
    bool open(const char *fn) {
        FILE *f = fopen(fn, "r");
        if (!f) { fprintf(stderr, "can't open %s\n", fn); return false; }
        char line[64];
        while (fgets(line, sizeof line, f)) if (line[0] > ' ') d.push_back((uint8_t)strtoul(line, nullptr, 16));
        fclose(f);
        return true;
    }
    // called once per clk cycle with the pdm_clk the SoC drives; returns the data line
    int tick(int clk_now) {
        int c = dly[1];
        dly[1] = dly[0];
        dly[0] = clk_now;
        if (c && !last_clk) i++;                     // a new mic clock period
        last_clk = c;
        if (i == 0 || i > d.size()) return 0;
        uint8_t v = d[i - 1];
        return c ? (v & 1) : ((v >> 1) & 1);
    }
};

