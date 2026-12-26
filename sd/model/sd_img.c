// The SD card model's storage (sd_card.sv, guide 44): the card's blocks in memory, backed by a
// raw image file, which is what a real card holds byte for byte (dd it to a card and back).
// Every block the card finishes programming is written through to the file at once, so the
// file is right even when the simulation is killed: a "power cut" leaves exactly the blocks
// the card had programmed. One card per simulation.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Verilator compiles this as C++; the DPI names must stay unmangled
#ifdef __cplusplus
extern "C" {
#endif

static uint8_t *img;
static long     nblk;
static FILE    *fp;

// Open (or, with an empty path, just allocate) the card. The card holds at least min_blocks
// 512-byte blocks, rounded up to a multiple of 1024 (the CSD's 512 KB capacity unit); a longer
// file sets the size. A missing file is created. Returns the number of blocks.
int sd_img_open(const char *path, int min_blocks)
{
    long len = 0;
    if (path && path[0]) {
        fp = fopen(path, "r+b");
        if (!fp) fp = fopen(path, "w+b");
        if (!fp) { perror(path); exit(1); }
        fseek(fp, 0, SEEK_END);
        len = ftell(fp);
        fseek(fp, 0, SEEK_SET);
    }
    nblk = (len + 511) / 512;
    if (nblk < min_blocks) nblk = min_blocks;
    nblk = (nblk + 1023) / 1024 * 1024;
    img = (uint8_t *)calloc((size_t)nblk, 512);
    if (!img) { fprintf(stderr, "sd_img: out of memory\n"); exit(1); }
    if (fp && len > 0 && fread(img, 1, (size_t)len, fp) != (size_t)len) {
        fprintf(stderr, "sd_img: short read of %s\n", path);
        exit(1);
    }
    return (int)nblk;
}

int sd_img_get(int blk, int off)
{
    if (blk < 0 || blk >= nblk || off < 0 || off > 511) return 0;
    return img[(long)blk * 512 + off];
}

void sd_img_set(int blk, int off, int val)
{
    if (blk < 0 || blk >= nblk || off < 0 || off > 511) return;
    img[(long)blk * 512 + off] = (uint8_t)val;
}

// the card has finished programming blk: into the file
void sd_img_commit(int blk)
{
    if (!fp || blk < 0 || blk >= nblk) return;
    if (fseek(fp, (long)blk * 512, SEEK_SET) != 0 ||
        fwrite(img + (long)blk * 512, 1, 512, fp) != 512 || fflush(fp) != 0) {
        perror("sd_img: write");
        exit(1);
    }
}

#ifdef __cplusplus
}
#endif
