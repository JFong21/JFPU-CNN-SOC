/* DPI-C: a pseudo-terminal for the board simulation's UART, so PC tools (host/ch_uci.py,
 * pyserial) can open the simulated board like a serial port. The slave's name is written to
 * the file given to pty_open and printed. Non-blocking: pty_getc returns -1 when nothing waits. */
#define _XOPEN_SOURCE 600
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>
#include <errno.h>

#ifdef __cplusplus
extern "C" {
#endif
static int mfd = -1;

int pty_open(const char *namefile) {
    mfd = posix_openpt(O_RDWR | O_NOCTTY);
    if (mfd < 0 || grantpt(mfd) || unlockpt(mfd)) { perror("pty"); return -1; }
    const char *sn = ptsname(mfd);
    struct termios t;
    int sfd = open(sn, O_RDWR | O_NOCTTY);
    if (sfd >= 0 && tcgetattr(sfd, &t) == 0) { cfmakeraw(&t); tcsetattr(sfd, TCSANOW, &t); close(sfd); }
    fcntl(mfd, F_SETFL, fcntl(mfd, F_GETFL) | O_NONBLOCK);
    FILE *f = fopen(namefile, "w");
    if (f) { fprintf(f, "%s\n", sn); fclose(f); }
    printf("UART on %s\n", sn);
    fflush(stdout);
    return 0;
}

int pty_getc(void) {
    unsigned char c;
    if (mfd < 0) return -1;
    int n = read(mfd, &c, 1);
    return n == 1 ? c : -1;
}

void pty_putc(int c) {
    unsigned char b = (unsigned char)c;
    if (mfd >= 0) { while (write(mfd, &b, 1) < 0 && errno == EAGAIN) usleep(100); }
}
#ifdef __cplusplus
}
#endif
