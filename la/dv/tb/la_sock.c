// DPI-C: a simulated UART's PC side over TCP, for la/host/la.py's SimTransport.
// Stream from the PC: bytes as they are, 0xFE 0x00 = 0xFE, 0xFE 0x01 = a serial break.
// la_sock_open(port_file) listens on 127.0.0.1, an ephemeral port, and writes the port number to
// port_file. la_sock_getc(): -1 nothing yet, 0..255 a byte, 256 a break, -2 the PC hung up.
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#ifdef __cplusplus
extern "C" {
#endif

static int lfd = -1, cfd = -1, esc = 0, seen = 0;

int la_sock_open(const char *port_file) {
    struct sockaddr_in a;
    socklen_t al = sizeof a;
    lfd = socket(AF_INET, SOCK_STREAM, 0);
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = 0;
    if (lfd < 0 || bind(lfd, (struct sockaddr *)&a, sizeof a) || listen(lfd, 1)) return -1;
    getsockname(lfd, (struct sockaddr *)&a, &al);
    fcntl(lfd, F_SETFL, O_NONBLOCK);
    FILE *f = fopen(port_file, "w");
    if (!f) return -1;
    fprintf(f, "%d\n", ntohs(a.sin_port));
    fclose(f);
    return ntohs(a.sin_port);
}

int la_sock_getc(void) {
    unsigned char c;
    if (cfd < 0) {
        cfd = accept(lfd, NULL, NULL);
        if (cfd < 0) return -1;
        int one = 1;
        setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        fcntl(cfd, F_SETFL, O_NONBLOCK);
        seen = 1;
    }
    for (;;) {
        ssize_t n = recv(cfd, &c, 1, 0);
        if (n == 0) return -2;
        if (n < 0) return (errno == EAGAIN || errno == EWOULDBLOCK) ? -1 : -2;
        if (esc) { esc = 0; return c == 1 ? 256 : 0xFE; }
        if (c == 0xFE) { esc = 1; continue; }
        return c;
    }
}

void la_sock_putc(int b) {
    unsigned char c = (unsigned char)b;
    if (cfd >= 0) {
        while (send(cfd, &c, 1, MSG_NOSIGNAL) < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) usleep(100);
    }
}

#ifdef __cplusplus
}
#endif
