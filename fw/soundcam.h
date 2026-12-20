// The sound-tracking pan head's firmware side, included by fw/smartcam.h: rtl/snd_track.sv's
// registers and the glue between them, fw/tracker.h and the camera loop.
//
//   SW3 up        tracking on: the servo is driven, a loud sound swings the camera to it, and in
//                 camera mode (SW1) the detector's person is kept in the middle of the picture.
//                 Off: the servo goes limp (no pulses) after returning to straight ahead
//   SW12..8       loudness threshold: a sound counts when its beam's mean power is at least
//                 2^SW (start around 20 and lower it until a clap is heard: the 7-seg's
//                 digit 6 shows 'S' for each loud block)
//   7-seg         with SW3 up and SW2 down: digit 7 the state (0 listen, 1 slew, 2 look,
//                 3 track), digit 6 'S' while the last block was loud, digit 5 the last loud
//                 sound's direction in 20-degree steps (0 = -90 .. 9 = +90), digits 3-0 the
//                 servo's pulse width in us
// The overlay draws the tracked person's box in magenta instead of green.
#pragma once
#include "soc.h"
#include "tracker.h"

#define SND_BASE       0x18000000u
#define SND_CTRL       REG(SND_BASE + 0x00)
#define SND_DOA        REG(SND_BASE + 0x04)
#define SND_PEAK       REG(SND_BASE + 0x0C)
#define SND_PEAK_POW   REG(SND_BASE + 0x10)
#define SND_SERVO_TGT  REG(SND_BASE + 0x20)
#define SND_SERVO_CUR  REG(SND_BASE + 0x24)
#define SND_MOVING     0x10000u
#define COL_TRACK      0xF0Fu

static track_t trk;
static int tracker_show(void);
static void show(uint32_t extra_leds);      // fw/detect.c
static uint32_t trk_on, trk_blk, trk_heard;

static int snd_moving(void) { return (SND_SERVO_CUR & SND_MOVING) != 0; }
static void trk_apply(void) { SND_SERVO_TGT = track_pulse_us(trk.pan); }

// from the main loop: the switch, and each new sound block
static void tracker_poll(void) {
    uint32_t on = (SWITCHES >> 3) & 1;
    if (on != trk_on) {
        trk_on = on;
        track_init(&trk);
        trk_apply();                       // straight ahead
        SND_CTRL = on;
        SND_PEAK = 0;
        trk_blk = (SND_DOA >> 8) & 0xFF;
        if (!on) show(0);                  // the usual display again
    }
    if (!on) return;
    uint32_t n = (SND_DOA >> 8) & 0xFF;
    if (n == trk_blk) return;
    trk_blk = n;
    // PEAK: the loudest block since the last look, blocks heard while the servo moved left out
    uint32_t pk = SND_PEAK, pp = SND_PEAK_POW;
    SND_PEAK = 0;
    int loud = (pk >> 31) && pp >= (1u << ((SWITCHES >> 8) & 31));
    trk_heard = (uint32_t)loud;
    if (track_sound(&trk, (int)(pk & 63), loud, snd_moving())) trk_apply();
    if (!((SWITCHES >> 2) & 1)) tracker_show();
}

// from overlay(), on each camera frame's boxes: the index of the tracked person's box, or -1
static int tracker_frame(const box_t *b, int n) {
    if (!trk_on || !cam_on) return -1;
    int p = trk.pan, i = track_frame(&trk, b, n, snd_moving());
    if (trk.pan != p) trk_apply();
    return i;
}

static uint32_t bcd4(uint32_t v);
static int tracker_show(void) {
    if (!trk_on) return 0;
    uint32_t us = SND_SERVO_CUR & 0xFFF, snd = (uint32_t)(trk.snd + 900) / 200u;
    SEG7_BLANK = trk_heard ? 0x10 : 0x50;
    SEG7 = (uint32_t)trk.state << 28 | 5u << 24 | snd << 20 | bcd4(us);
    return 1;
}
