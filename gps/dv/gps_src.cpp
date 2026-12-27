/* Simulation sample source for gps_unit (+define+GPS_FILE_SRC): the bytes of the file named by
 * the GPS_FILE environment variable, one per call, then -1. */
#include <stdio.h>
#include <stdlib.h>

extern "C" int gps_src_byte(void) {
    static FILE *f;
    static int opened, done;
    static unsigned char buf[1 << 16];
    static size_t n, i;
    if (!opened) {
        const char *p = getenv("GPS_FILE");
        opened = 1;
        f = p ? fopen(p, "rb") : NULL;
        if (p && !f) perror(p);
    }
    if (done || !f) return -1;
    if (i == n) {
        n = fread(buf, 1, sizeof buf, f);
        i = 0;
        if (n == 0) {
            done = 1;
            return -1;
        }
    }
    return buf[i++];
}
