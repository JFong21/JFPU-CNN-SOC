// The smart camera's firmware side, included by fw/detect.c: the OV7670 over SCCB, the VGA
// overlay (boxes on the monitor), and the zone alarm.
//
//   SW1 up        camera mode: the OV7670 on Pmods JC/JD feeds the detector, no PC needed.
//                 Off: frames come over Ethernet or the UART as before
//   BTNL / BTNR   step the alarm zone: none, left third, middle third, right third, whole frame
//   LED10         camera found (its SCCB product id read 0x76) and running
//   LED11         alarm: a person's box centre is inside the zone (also on Pmod JB pin 1,
//                 for a buzzer or relay)
//   BTNU          step the counting line: none, vertical through the middle, horizontal
//   BTND          zero the in/out totals
//   SW2 up        7-seg shows people in (digits 7-4) and out (3-0), decimal
//   SW3 up        sound tracking: the pan servo turns the camera to sounds and follows the
//                 person (fw/soundcam.h, fw/tracker.h); the tracked box is drawn in magenta
// The monitor shows the frame RAM (the camera's frame, or the last Ethernet frame) with each
// person's box in green, the zone in yellow (red while the alarm is on) and the counting line in
// cyan (only a vertical or horizontal one can be drawn). People counting (fw/counter.h) runs on
// every frame's boxes; fw/people.h reports the crossings over Ethernet.
#pragma once
#include "soc.h"
#include "boxes.h"
#include "counter.h"

#define VGA_BASE    0x150E0000u
#define VGA_CTRL    REG(VGA_BASE + 0x00)
#define VGA_STATUS  REG(VGA_BASE + 0x04)
#define VGA_COMMIT  REG(VGA_BASE + 0x08)
#define VGA_BG      REG(VGA_BASE + 0x0C)
#define VGA_POS(i)  REG(VGA_BASE + 0x40 + 8 * (i))
#define VGA_CFG(i)  REG(VGA_BASE + 0x44 + 8 * (i))
#define VGA_ON      0x1u
#define VGA_FRAME   0x2u
#define RECT_EN     0x10000u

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

#define N_BOX_RECTS 6                    // rects 0..5 for people, 6 the counting line, 7 the zone
#define LINE_RECT   6
#define ZONE_RECT   7
#define COL_BOX     0x0F0u
#define COL_ZONE    0xFF0u
#define COL_ALARM   0xF00u
#define COL_LINE    0x0FFu

static uint32_t cam_on, zone, n_people, alarm, sw1_q, line_preset;
static counter_t cnt;
static const char *frame_src = "none";   // where the last frame came from: cam, eth, uart
static void people_frame(const box_t *b, int n);     // fw/people.h
#include "soundcam.h"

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
static int cam_start(void) {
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

static void cam_stop(void) {
    CAM_CTRL = CAM_XCLK | CAM_RESET_N;       // stops after the frame in flight; Ethernet video again
    ETH_STATUS = ST_FRAME;                   // a camera frame left ready is not an Ethernet frame
    cam_on = 0;
    alarm = 0;                               // it came from the camera's last frame
}

// ---- overlay and zone ------------------------------------------------------------------------------
static const uint8_t zones[5][4] = {         // x0, y0, x1, y1; 0 = no zone
    {0, 0, 0, 0}, {0, 0, 52, 119}, {53, 0, 106, 119}, {107, 0, 159, 119}, {0, 0, 159, 119},
};

static void vga_start(void) {
    for (int i = 0; i < 8; i++) VGA_CFG(i) = 0;
    VGA_COMMIT = 1;
    VGA_CTRL = VGA_ON | VGA_FRAME;
}

static uint32_t smartcam_leds(void) { return (cam_on ? 0x400u : 0) | (alarm ? 0x800u : 0); }
static void smartcam_show(void) { LEDS = (LEDS & ~0xC00u) | smartcam_leds(); }

// the shadow registers are copied at the vertical blank: wait out a COMMIT not yet taken, or
// the writes after it would be shown in its place (at most one frame, 16.8 ms)
static void vga_wait(void) { while (VGA_STATUS & 1) ; }

// the zone and the counting line, then COMMIT (with whatever boxes were written before)
static void draw_zone(void) {
    const uint8_t *z = zones[zone];
    vga_wait();
    VGA_POS(ZONE_RECT) = z[0] | (uint32_t)z[1] << 8 | (uint32_t)z[2] << 16 | (uint32_t)z[3] << 24;
    VGA_CFG(ZONE_RECT) = zone ? RECT_EN | (alarm ? COL_ALARM : COL_ZONE) : 0;
    uint32_t x0 = cnt.ax < cnt.bx ? cnt.ax : cnt.bx, x1 = cnt.ax ^ cnt.bx ^ x0;
    uint32_t y0 = cnt.ay < cnt.by ? cnt.ay : cnt.by, y1 = cnt.ay ^ cnt.by ^ y0;
    VGA_POS(LINE_RECT) = x0 | y0 << 8 | x1 << 16 | y1 << 24;
    VGA_CFG(LINE_RECT) = cnt_line_on(&cnt) && (x0 == x1 || y0 == y1) ? RECT_EN | COL_LINE : 0;
    VGA_COMMIT = 1;
}

static void set_line(int ax, int ay, int bx, int by) {
    counter_set_line(&cnt, ax, ay, bx, by);
    draw_zone();
}

static const uint8_t line_presets[3][4] = {{0, 0, 0, 0}, {80, 0, 80, 119}, {0, 60, 159, 60}};

// decode the grid in ACT_BUF0, draw the boxes and the zone, and set the alarm
static void overlay(void) {
    static int8_t g[GRID_BYTES];
    volatile uint8_t *src = (volatile uint8_t *)ACT_BUF0;
    for (uint32_t i = 0; i < GRID_BYTES; i++) g[i] = (int8_t)rd8(src + i);
    box_t b[BOX_MAX];
    int n = decode_boxes(g, b);
    int tk = tracker_frame(b, n);           // the sound-tracking pan head (fw/soundcam.h)
    const uint8_t *z = zones[zone];
    alarm = 0;
    for (int i = 0; i < n; i++) {
        int cx = (b[i].x0 + b[i].x1) >> 1, cy = (b[i].y0 + b[i].y1) >> 1;
        if (zone && cx >= z[0] && cx <= z[2] && cy >= z[1] && cy <= z[3]) alarm = 1;
    }
    vga_wait();
    for (int i = 0; i < N_BOX_RECTS; i++) {
        if (i < n) {
            // decode_boxes' x1, y1 are one past the box; the overlay's edges are inclusive
            uint32_t x1 = b[i].x1 > b[i].x0 ? b[i].x1 - 1u : b[i].x1;
            uint32_t y1 = b[i].y1 > b[i].y0 ? b[i].y1 - 1u : b[i].y1;
            VGA_POS(i) = b[i].x0 | (uint32_t)b[i].y0 << 8 | x1 << 16 | y1 << 24;
            VGA_CFG(i) = RECT_EN | (i == tk ? COL_TRACK : COL_BOX);
        } else VGA_CFG(i) = 0;
    }
    n_people = (uint32_t)n;
    draw_zone();
    people_frame(b, n);
}

// buttons and SW1, from the main loop
static void smartcam_poll(void) {
    uint32_t bt = BUTTONS, z0 = zone;
    if (bt & BTN_PRESSED(BTN_R)) { BUTTONS = BTN_PRESSED(BTN_R); zone = zone == 4 ? 0 : zone + 1; }
    if (bt & BTN_PRESSED(BTN_L)) { BUTTONS = BTN_PRESSED(BTN_L); zone = zone == 0 ? 4 : zone - 1; }
    if (bt & BTN_PRESSED(BTN_U)) {
        BUTTONS = BTN_PRESSED(BTN_U);
        line_preset = line_preset == 2 ? 0 : line_preset + 1;
        const uint8_t *l = line_presets[line_preset];
        set_line(l[0], l[1], l[2], l[3]);
    }
    if (bt & BTN_PRESSED(BTN_D)) { BUTTONS = BTN_PRESSED(BTN_D); counter_reset_counts(&cnt); }
    uint32_t was = smartcam_leds();
    if (zone != z0) { alarm = 0; draw_zone(); }
    uint32_t sw1 = (SWITCHES >> 1) & 1;      // act on the edge: a missing camera is tried once
    if (sw1 && !sw1_q) cam_on = (uint32_t)cam_start();
    if (!sw1 && sw1_q && cam_on) cam_stop();
    sw1_q = sw1;
    if (smartcam_leds() != was) smartcam_show();
}
