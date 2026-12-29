// Verilator testbench for the whole SoC running real firmware.
//   soc_sim [+cycles=N] [+sw=0xHHHH] [+trace] [+pty] [+tcp=PORT] [+udp=PORT] [+uart_div=N]
//           [+uart_loop] [+cov=FILE] [+eth1x]
// +pty connects the SoC's UART to a pseudo-terminal and prints its path, so a real
// host program (host/cnn_host.py --port /dev/pts/N) can talk to the simulated board.
// +tcp=PORT does the same on a TCP socket at 127.0.0.1:PORT (pyserial "socket://..."), for
// systems whose ptys can't be put in raw mode (WSL1). A host can reconnect any number of times.
// +udp=PORT puts a PC on the Ethernet side (RMII, see EthModel) and a control channel on UDP
// 127.0.0.1:PORT; scripts/sys_test.py drives both.
// uart_div must match the UART_DIV the model was built with (the Makefile uses 16).
// +uart_loop sends every byte the SoC transmits straight back to it (fw/systest.c).
// A clause 22 PHY model answers MDIO reads (MdioModel). eth_clk runs at half the clock, or at the
// clock with +eth1x (the 50 MHz WireGuard board build, make wg-soc-test-50).
// +cov=FILE writes Verilator coverage there when the model was built with VCOV=1.
// +pdm=FILE plays a PDM microphone on pdm_dat[0] (the keyword spotter's mic, PROG=kws): one hex
// digit per mic clock, bit 0 = the line while pdm_clk is high, bit 1 = while it is low, each
// driven 20 ns after the clock edge (a MEMS mic's output delay). After the file the line holds 0.
// Prints the firmware's console output, ends when firmware writes SCRATCH
// (1 = pass, anything else = fail) or on timeout. Exit code 0 only on pass.
// SVAs in wb_checker / accel_top stop the run with an error if they fire.
// +tap=NAME puts a Linux TAP device (which must exist: `ip tuntap add NAME mode tap`) on the RMII
// pins instead (the Ethernet build, NIC=1, guide 45): every frame Linux sends out of NAME goes to
// the SoC, FCS added, and every frame the SoC sends with a good FCS goes to Linux. So Linux's
// own ping, nc or Python sockets talk to the program in the model (scripts/xv6_net_sim.py).
// Frames of EtherType 0x88B5 (IEEE "local experimental") are for the testbench, not the SoC:
// their payload is a tag and a frame, for the frames Linux can't send through a TAP device:
//   RAW! frame    exactly these bytes, FCS added, no padding to 60 (runts)
//   BAD! frame    padded to 60 as usual, with a broken FCS
//   CUT! n frame  the frame with its FCS, cut off after n (u16) bytes: carrier lost mid-frame
// +jtag=PORT puts the SoC's JTAG pins on an OpenOCD remote_bitbang port (127.0.0.1:PORT), so
// OpenOCD + GDB can debug the running firmware (guide 36, dv/scripts/gdb_soc_test.sh). The run
// then goes on until OpenOCD quits (or +cycles), whatever the firmware writes to SCRATCH.
// +vga=DIR grabs every whole VGA frame off the pins (the graphics build, PROG=gfx, guide 39) into
// DIR/frameNNN.ppm, 640x480, each 4-bit colour x 17. vga_sof is high while pixel (0, 0) is out;
// a pixel lasts 4 clocks (25 MHz), so pixel (x, y) is sampled 4 (800 y + x) clocks after it rose.
// Built with -DDDR_CLK (the WMEM=1 detector, Makefile): ui_clk, the MIG's user clock that runs
// the DDR2 model, toggles at 81.25 MHz between the 100 MHz clk edges (DDR_UI_HALF_PS).
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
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
#include "Vsoc_top.h"
#include "verilated.h"
#include "jtag_bitbang.hpp"      // ip/riscv-core/tb
#if VM_TRACE
#include "verilated_vcd_c.h"
#endif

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

// SIGUSR1 prints the cycle count and carries on: a host script that drives the model (xv6_sim.py)
// asks it when something it waits for shows up
static volatile sig_atomic_t g_report = 0;
static void on_usr1(int) { g_report = 1; }

int main(int argc, char **argv) {
    signal(SIGUSR1, on_usr1);
    auto ctx = std::make_unique<VerilatedContext>();
    ctx->commandArgs(argc, argv);
    auto top = std::make_unique<Vsoc_top>(ctx.get());

    unsigned long long max_cycles = 50000000ull;
    unsigned sw = 0x8000;                       // SW15 = simulation/batch mode
    bool trace = false;
    const char *cov_file = nullptr;
    UartModel uart;
    EthModel eth;
    int tcp_port = 0;
    MdioModel mdio;
    PdmModel pdm;
    bool pdm_on = false;
    JtagBitbang jtag;
    VgaGrab vga;
    bool max_set = false;
    bool eth1x = false;                         // +eth1x: eth_clk = clk (a 50 MHz board build, -clk_mhz 50)
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "+jtag=", 6))   jtag.listen_on(atoi(argv[i] + 6));
        if (!strncmp(argv[i], "+pdm=", 5))    { if (!pdm.open(argv[i] + 5)) return 2; pdm_on = true; }
        if (!strncmp(argv[i], "+tcp=", 5))    tcp_port = atoi(argv[i] + 5);
        if (!strncmp(argv[i], "+udp=", 5))    eth.open(atoi(argv[i] + 5));
        if (!strncmp(argv[i], "+tap=", 5))    eth.open_tap(argv[i] + 5);
        if (!strncmp(argv[i], "+cycles=", 8)) { max_cycles = strtoull(argv[i] + 8, nullptr, 0); max_set = true; }
        if (!strncmp(argv[i], "+sw=", 4))     sw = strtoul(argv[i] + 4, nullptr, 0);
        if (!strcmp(argv[i], "+trace"))       trace = true;
        if (!strcmp(argv[i], "+eth1x"))       eth1x = true;
        if (!strcmp(argv[i], "+pty"))         uart.fd = 0;
        if (!strncmp(argv[i], "+uart_div=", 10)) uart.div = atoi(argv[i] + 10);
        if (!strcmp(argv[i], "+uart_loop"))   uart.loop = true;
        if (!strncmp(argv[i], "+cov=", 5))    cov_file = argv[i] + 5;
        if (!strncmp(argv[i], "+vga=", 5))    { vga.dir = argv[i] + 5; vga.on = true; }
    }
    if (jtag.lfd >= 0 && !max_set) max_cycles = ~0ull;      // until the debugger is done
    jtag.hold = 6;
#if VM_TRACE
    std::unique_ptr<VerilatedVcdC> tfp;
    if (trace) {
        ctx->traceEverOn(true);
        tfp = std::make_unique<VerilatedVcdC>();
        top->trace(tfp.get(), 99);
        tfp->open("soc.vcd");
    }
#endif
    if (uart.fd == 0) uart.open_pty();
    if (tcp_port) uart.open_tcp(tcp_port);
    top->sw = sw;
    top->mav_rxd = 1;                 // the SAR slot's MAVLink line idles high
    top->mdio_i = 1;
    uint8_t digits[8];
    memset(digits, 0xFF, sizeof digits);
    top->uart_rxd = 1;
    top->btn = 0;
    top->mdio_i = 1;
    top->clk = 0;
    top->rst_n = 0;
    top->eval();

    unsigned long long cyc = 0;
    int result = -1;
#ifdef DDR_CLK
    const unsigned long long DDR_UI_HALF_PS = 6154;     // 12.308 ns: 81.25 MHz
    unsigned long long ui_next = DDR_UI_HALF_PS;
    top->ui_clk = 0;
    // every ui_clk edge up to and including time t (ps), before the clk edge at t
    auto ui_until = [&](unsigned long long t) {
        while (ui_next <= t) { top->ui_clk = !top->ui_clk; top->eval(); ui_next += DDR_UI_HALF_PS; }
    };
#else
    auto ui_until = [](unsigned long long) {};
#endif
    for (; cyc < max_cycles && !ctx->gotFinish(); cyc++) {
        if (g_report) { g_report = 0; printf("[cycle %llu]\n", cyc); fflush(stdout); }
        if (cyc == 5) top->rst_n = 1;
        if (eth.rst && --eth.rst == 0) top->rst_n = 1;
        else if (eth.rst) top->rst_n = 0;
        top->btn = eth.btn_hold > 0 ? (eth.btn_hold--, eth.btn) : 0;
        if (eth.sw >= 0) { top->sw = eth.sw; eth.sw = -1; }
        // 50 MHz: rising with every other clk edge, or with every one (+eth1x: clk is 50 MHz too)
        const bool eth_edge = eth1x || !(cyc & 1);
        top->eth_clk = eth_edge;
        if (eth.fd < 0 && eth.tap < 0) {             // no host: a few preamble-only dibits (no SFD, so no frame), then idle
            top->rmii_crs_dv = cyc >= 100 && cyc < 120;
            top->rmii_rxd = (cyc >= 100 && cyc < 120) ? ((cyc & 2) ? 1 : 2) : 0;
        }
        ui_until(cyc * 10000ULL);
        top->clk = 1; top->eval();
        if (eth_edge) eth.tx_sample(top->rmii_tx_en, top->rmii_txd);
        vga.tick(cyc, top->vga_sof, top->vga_r, top->vga_g, top->vga_b);
#if VM_TRACE
        if (tfp) tfp->dump(ctx->time());
#endif
        ctx->timeInc(5);
        ui_until(cyc * 10000ULL + 5000);
        top->clk = 0; if (eth1x) top->eth_clk = 0; top->eval();
#if VM_TRACE
        if (tfp) tfp->dump(ctx->time());
#endif
        ctx->timeInc(5);
        uart.tick(top->uart_txd);
        top->uart_rxd = uart.line_to_soc();
        if (jtag.lfd >= 0) {
            jtag.tick(top->jtag_tdo);
            top->jtag_tck = jtag.tck; top->jtag_tms = jtag.tms; top->jtag_tdi = jtag.tdi;
            if (jtag.quit) { result = 1; break; }
        }
        if (eth.fd >= 0 || eth.tap >= 0) {
            // RMII inputs change between eth_clk rising edges
            if (eth1x || (cyc & 1)) {
                uint8_t d = 0;
                if (!eth.rxq.empty()) { d = eth.rxq.front(); eth.rxq.pop_front(); }
                top->rmii_crs_dv = d >> 2;
                top->rmii_rxd = d & 3;
            }
            eth.rx_poll();
            for (int k = 0; k < 8; k++) if (!((top->an_n >> k) & 1)) digits[k] = top->seg_n;
            if (eth.get_pending) {
                eth.get_pending = false;
                std::string s = "ST";
                s += (char)(top->leds & 0xFF); s += (char)(top->leds >> 8);
                s.append((const char *)digits, 8);
                for (int k = 0; k < 8; k++) s += (char)(cyc >> (8 * k));
                eth.reply(s);
            }
            if (eth.end) { result = 1; break; }
        }
        mdio.tick(top->mdc, top->mdio_o, top->mdio_oe);
        top->mdio_i = mdio.line;
        if (pdm_on) top->pdm_dat = pdm.tick(top->pdm_clk);
        if (top->console_we) { putchar(top->console_data); fflush(stdout); }
        // with a host on +udp only END! ends the run: a stray 'Z' in a frame's pixels mustn't
        if (top->scratch_we && eth.fd < 0) {
            result = top->scratch;
            if (jtag.lfd < 0) break;
            printf("[scratch 0x%x at cycle %llu]\n", top->scratch, cyc); fflush(stdout);
        }
    }
    top->final();
#if VM_COVERAGE
    if (cov_file) ctx->coveragep()->write(cov_file);
#else
    (void)cov_file;
#endif
#if VM_TRACE
    if (tfp) tfp->close();
#endif
    if (result == 1) { printf("SIM PASS after %llu cycles\n", cyc); return 0; }
    if (result < 0)  printf("SIM TIMEOUT after %llu cycles\n", cyc);
    else             printf("SIM FAIL (scratch=0x%x) after %llu cycles\n", result, cyc);
    return 1;
}
