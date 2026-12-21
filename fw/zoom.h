// Zoom scan for the drone's colour camera (fw/sar.c): instead of the OV7670's whole picture
// shrunk to 160x120, look at a window of its full 640x480 sensor at 2x or 4x the detail, and
// step the window across the picture, one tile per detector frame.
//
//   zoom 1   QVGA (the sensor shrinks 640x480 to 320x240), the FPGA keeps every other pixel
//            and line (rtl/cam_dvp.sv DECIM): the whole view, 23 cm per pixel at 40 m
//   zoom 2   VGA, a 320x240 window, DECIM: a quarter of the view, 12 cm per pixel, 4 tiles
//   zoom 4   VGA, a 160x120 window, no DECIM: 1/16 of the view, 6 cm per pixel, 16 tiles
//
// Tiles are visited row by row, every other row backwards (a serpentine), so the window
// never jumps across the picture. The box of a person in a tile is mapped back to the whole
// view before geotagging (sar_view_t, fw/sarcore.h), so a find is in the same place whatever
// the zoom. No MMIO here: fw/sar.c writes the registers, fw/test_sar.py tests this on the PC.
#pragma once
#include <stdint.h>
#include "sarcore.h"

// The sensor's window registers count pixels from an internal origin: the whole 640x480
// picture is HSTART 158 .. HSTOP 14 (wrapping at 784) and VSTART 10 .. VSTOP 490 in VGA mode
// (the Linux ov7670 driver's values)
#define ZOOM_H0     158
#define ZOOM_V0     10
#define ZOOM_HWRAP  784
// Frames dropped after the window moves. The firmware writes the window before it ARMs the
// capture, so the captured frame never straddles the move; 0 is right if the sensor takes the
// new window at its next frame. Raise it if the real sensor shows a frame of settling.
#define ZOOM_SKIP   0
// The window is opened a little past the tile (right and bottom): rtl/cam_dvp.sv keeps the
// top-left 160x120 of whatever comes and drops the rest, but a frame even one pixel or line
// short never completes. The real sensor's window edges are only nominal, so leave slack.
#define ZOOM_MARGIN_H 8
#define ZOOM_MARGIN_V 4

// VGA RGB565 straight off the sensor, for zoom 2 and 4. PCLK = XCLK 25 MHz / 4 (CLKRC) =
// 6.25 MHz, as in QVGA: rtl/cam_dvp.sv samples PCLK on a 50 MHz clock and needs <= 12.5 MHz.
// A VGA frame takes as long whatever the window, ~7.8 frames/s.
static const uint8_t ov7670_vga[][2] = {
    {0x11, 0x03},   // CLKRC: internal clock = XCLK / 4
    {0x12, 0x04},   // COM7: VGA, RGB
    {0x0C, 0x00},   // COM3: no scaling, no DCW
    {0x3E, 0x00},   // COM14: PCLK not divided, no manual scaling
    {0x70, 0x3A}, {0x71, 0x35}, {0x72, 0x11}, {0x73, 0xF0}, {0xA2, 0x02},   // scaling: off
};

static int zoom_ok(int z) { return z == 1 || z == 2 || z == 4; }
static int zoom_tiles(int z) { return z * z; }

// tile i of a z x z sweep -> its column and row
static void zoom_cell(int z, int i, int *col, int *row) {
    int r = i / z, c = i % z;
    *row = r;
    *col = (r & 1) ? z - 1 - c : c;
}

// what tile i shows, in the whole view's 160x120 pixels
static void zoom_view(int z, int i, sar_view_t *v) {
    int c, r;
    zoom_cell(z, i, &c, &r);
    v->z = z;
    v->ox = c * (160 / z);
    v->oy = r * (120 / z);
    v->first = i == 0;
}

// the six window registers for tile i (plus the margin) -> r[k] = {register, value}. HSTART/HSTOP keep their
// top 8 bits in 0x17/0x18 and the low 3 in HREF (0x32) [2:0]/[5:3]; VSTART/VSTOP their top 8 in
// 0x19/0x1A and the low 2 in VREF (0x03) [1:0]/[3:2]
static void zoom_window(int z, int i, uint8_t r[6][2]) {
    int c, w;
    zoom_cell(z, i, &c, &w);
    int ww = 640 / z, wh = 480 / z;
    int hs = (ZOOM_H0 + c * ww) % ZOOM_HWRAP, he = (hs + ww + ZOOM_MARGIN_H) % ZOOM_HWRAP;
    int vs = ZOOM_V0 + w * wh, ve = vs + wh + ZOOM_MARGIN_V;
    r[0][0] = 0x17; r[0][1] = (uint8_t)(hs >> 3);
    r[1][0] = 0x18; r[1][1] = (uint8_t)(he >> 3);
    r[2][0] = 0x32; r[2][1] = (uint8_t)(0x80 | (he & 7) << 3 | (hs & 7));
    r[3][0] = 0x19; r[3][1] = (uint8_t)(vs >> 2);
    r[4][0] = 0x1A; r[4][1] = (uint8_t)(ve >> 2);
    r[5][0] = 0x03; r[5][1] = (uint8_t)((ve & 3) << 2 | (vs & 3));
}
