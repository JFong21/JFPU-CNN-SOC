// The OV7670 camera module through rtl/cam_dvp.sv: its registers, SCCB (the camera's I2C-like
// control bus, bit-banged), and starting it in QVGA RGB565. Shared by the smart camera
// (fw/smartcam.h) and the search drone (fw/sar.c). The includer defines ETH_STATUS and ST_FRAME
// (the frame RAM's "frame ready" flag, which the camera's frames set too).
#pragma once
#include "soc.h"

#define CAM_BASE    0x150F0000u
#define CAM_CTRL    REG(CAM_BASE + 0x00)
#define CAM_ARM     REG(CAM_BASE + 0x04)
#define CAM_STATUS  REG(CAM_BASE + 0x08)
#define CAM_SIZE    REG(CAM_BASE + 0x0C)
#define CAM_SCCB    REG(CAM_BASE + 0x10)
#define CAM_RUN     0x1u
#define CAM_OWN     0x2u
#define CAM_DECIM   0x4u
#define CAM_XCLK    0x10u
#define CAM_RESET_N 0x100u

static void cam_delay(uint32_t n) { for (volatile uint32_t i = 0; i < n; i++) ; }

// ---- SCCB (the OV7670's I2C-like bus), bit-banged at ~50 kHz ------------------------------------
static void sccb(uint32_t c, uint32_t d) { CAM_SCCB = c | (d << 1); cam_delay(100); }
static void sccb_start(void) { sccb(1, 1); sccb(1, 0); sccb(0, 0); }
static void sccb_stop(void)  { sccb(0, 0); sccb(1, 0); sccb(1, 1); }
static void sccb_byte(uint32_t v) {
    for (int i = 7; i >= 0; i--) { uint32_t b = (v >> i) & 1; sccb(0, b); sccb(1, b); sccb(0, b); }
    sccb(0, 1); sccb(1, 1); sccb(0, 1);  // the 9th bit: don't care in SCCB
}
static uint32_t sccb_read_byte(void) {
    uint32_t v = 0;
    for (int i = 0; i < 8; i++) {
        sccb(0, 1); sccb(1, 1);
        v = (v << 1) | ((CAM_SCCB >> 2) & 1);
        sccb(0, 1);
    }
    sccb(0, 1); sccb(1, 1); sccb(0, 1);  // NA
    return v;
}
static void cam_wr(uint32_t reg, uint32_t val) {
    sccb_start(); sccb_byte(0x42); sccb_byte(reg); sccb_byte(val); sccb_stop();
}
static uint32_t cam_rd(uint32_t reg) {
    sccb_start(); sccb_byte(0x42); sccb_byte(reg); sccb_stop();
    sccb_start(); sccb_byte(0x43);
    uint32_t v = sccb_read_byte();
    sccb_stop();
    return v;
}

// QVGA (320x240) RGB565, PCLK = XCLK 25 MHz / 2 (CLKRC) / 2 (COM14) = 6.25 MHz, ~15 fps; the
// FPGA keeps every other pixel and line (CAM_DECIM). Values from the Linux ov7670 driver's QVGA
// RGB565 mode; colour and exposure tuning is left at the sensor's auto defaults.
static const uint8_t ov7670_qvga[][2] = {
    {0x11, 0x01},   // CLKRC: internal clock = XCLK / 2
    {0x12, 0x14},   // COM7: QVGA, RGB
    {0x0C, 0x04},   // COM3: DCW (scaling) on
    {0x3E, 0x19},   // COM14: DCW and scaled PCLK, PCLK / 2
    {0x70, 0x3A}, {0x71, 0x35}, {0x72, 0x11}, {0x73, 0xF1}, {0xA2, 0x02},   // scaling
    {0x17, 0x14}, {0x18, 0x02}, {0x32, 0xA4},   // HSTART 164, HSTOP 20
    {0x19, 0x03}, {0x1A, 0x7B}, {0x03, 0x0A},   // VSTART 14, VSTOP 494
    {0x40, 0xD0},   // COM15: RGB565, full range
    {0x8C, 0x00},   // RGB444 off
    {0x3A, 0x04},   // TSLB
    {0x15, 0x00},   // COM10: VSYNC high in the blank, HREF high on data, PCLK free-running
    {0x13, 0xE7},   // COM8: auto exposure, gain, white balance
    {0x4F, 0xB3}, {0x50, 0xB3}, {0x51, 0x00}, {0x52, 0x3D}, {0x53, 0xA7}, {0x54, 0xE4},  // RGB matrix
    {0x58, 0x9E},
    {0x3D, 0xC0},   // COM13: gamma, UV saturation auto
};

// returns 1 if a camera answered with the OV7670's product id and is now capturing
__attribute__((unused)) static int cam_start(void) {   // unused in fw/pintest.c
    CAM_CTRL = CAM_XCLK;                     // clock on, sensor held in reset
    cam_delay(20000);
    CAM_CTRL = CAM_XCLK | CAM_RESET_N;
    cam_delay(200000);
    if (cam_rd(0x0A) != 0x76) { CAM_CTRL = 0; return 0; }
    cam_wr(0x12, 0x80);                      // COM7: register reset
    cam_delay(200000);
    for (uint32_t i = 0; i < sizeof ov7670_qvga / sizeof ov7670_qvga[0]; i++)
        cam_wr(ov7670_qvga[i][0], ov7670_qvga[i][1]);
    CAM_CTRL = CAM_XCLK | CAM_RESET_N | CAM_OWN | CAM_DECIM;
    ETH_STATUS = ST_FRAME;                   // whatever was ready came from somewhere else
    CAM_ARM = 1;
    return 1;
}
