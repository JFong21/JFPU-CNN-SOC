// The cable for the whole-board simulation: Ethernet frames between the simulated RMII pins and
// either a Linux TAP device ("tap:<name>": the PC is Linux itself, with its own UDP and ARP) or
// a Unix datagram socket ("unix:<path>": a Python "PC" in deflate/dv/simpc.py; the board binds
// <path>.sim and sends to <path>.pc). Frames carry no preamble or FCS here (the testbench adds
// and checks those). Non-blocking: net_recv returns 0 when nothing is waiting, -1 when the
// Python side says it is finished (a datagram shorter than an Ethernet header).
#include <fcntl.h>
#include <linux/if_tun.h>
#include <net/if.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#ifdef __cplusplus
extern "C" {
#endif

static int fd = -1, mode = 0;
static struct sockaddr_un peer;

int net_open(const char *spec) {
    if (!strncmp(spec, "tap:", 4)) {
        struct ifreq ifr;
        fd = open("/dev/net/tun", O_RDWR | O_NONBLOCK);
        if (fd < 0) { perror("open /dev/net/tun"); return -1; }
        memset(&ifr, 0, sizeof ifr);
        ifr.ifr_flags = IFF_TAP | IFF_NO_PI;
        strncpy(ifr.ifr_name, spec + 4, IFNAMSIZ - 1);
        if (ioctl(fd, TUNSETIFF, &ifr) < 0) { perror("TUNSETIFF"); return -1; }
        mode = 1;
        return 0;
    }
    if (!strncmp(spec, "unix:", 5)) {
        struct sockaddr_un a;
        fd = socket(AF_UNIX, SOCK_DGRAM, 0);
        memset(&a, 0, sizeof a);
        a.sun_family = AF_UNIX;
        snprintf(a.sun_path, sizeof a.sun_path, "%s.sim", spec + 5);
        unlink(a.sun_path);
        if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0) { perror("bind"); return -1; }
        fcntl(fd, F_SETFL, O_NONBLOCK);
        memset(&peer, 0, sizeof peer);
        peer.sun_family = AF_UNIX;
        snprintf(peer.sun_path, sizeof peer.sun_path, "%s.pc", spec + 5);
        mode = 2;
        return 0;
    }
    return -1;
}

int net_recv(unsigned char *b) {
    int n = mode == 1 ? (int)read(fd, b, 2048) : (int)recv(fd, b, 2048, 0);
    if (n < 0) return 0;
    if (mode == 2 && n < 14) return -1;
    return n;
}

void net_send(const unsigned char *b, int n) {
    if (mode == 1) {
        if (write(fd, b, n) < 0) perror("tap write");
    } else if (mode == 2) {
        sendto(fd, b, n, 0, (struct sockaddr *)&peer, sizeof peer);
    }
}

#ifdef __cplusplus
}
#endif
