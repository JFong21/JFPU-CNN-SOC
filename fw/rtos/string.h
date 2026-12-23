// The four C library string functions the FreeRTOS kernel calls. The firmware is built
// -ffreestanding -nostdlib, with no C library at all, so this header stands in for <string.h>
// and fw/rtos/libc.c has the code.
#pragma once
#include <stddef.h>

void  *memset(void *dst, int c, size_t n);
void  *memcpy(void *dst, const void *src, size_t n);
int    memcmp(const void *a, const void *b, size_t n);
size_t strlen(const char *s);
char  *strcpy(char *dst, const char *src);
