// fw/fpbench.c on the PC (make fp-test, -DFP_HOST): just enough of soc.h, printing to stdout
#include <stdint.h>
#include <stdio.h>
static uint32_t host_cycles;
#define CYCLES (host_cycles)
static inline void putc_(char c) { putchar(c); }
static inline void puts_(const char *s) { fputs(s, stdout); }
static inline void puthex(uint32_t v) { printf("%08x", v); }
static inline void putdec(uint32_t v) { printf("%u", (unsigned)v); }
