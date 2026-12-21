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
#include "ov7670.h"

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
