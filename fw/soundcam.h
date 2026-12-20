// The sound-tracking pan head's firmware side, included by fw/smartcam.h: rtl/snd_track.sv's
// registers and the glue between them, fw/tracker.h and the camera loop. It works with either
// build of snd_track (CTRL[8] says which): the line of mics and the servo (180 degrees), or the
// ring of mics and the stepper (all the way round, docs/learn/19).
//
//   SW3 up        tracking on: the motor is driven, a loud sound swings the camera to it, and in
//                 camera mode (SW1) the detector's person is kept in the middle of the picture.
//                 Off: the camera returns to straight ahead, then the motor goes limp.
//                 Without the camera (SW1 down) the head just turns to each loud sound.
//                 Ring: the first switch-on homes the stepper (it looks for the home switch
//                 up to 100 degrees one way, then 187 the other: so it must start within 90
//                 degrees of the front, as it is left when switched off). No switch found: the
//                 front is wherever it started. 7-seg digit 7 shows 'b' while homing
//   SW12..8       loudness threshold: a sound counts when its beam's mean power is at least
//                 2^SW (start around 20 and lower it until a clap is heard: the 7-seg's
//                 digit 6 shows 'S' for each loud block)
//   7-seg         with SW3 up and SW2 down: digit 7 the state (0 listen, 1 slew, 2 look,
//                 3 track), digit 6 'S' while the last block was loud, digit 5 the last loud
//                 sound's direction (line: 20-degree steps, 0 = -90 .. 9 = +90; ring: 40-degree
//                 steps, 0 = -180 .. 8 = +140), digits 3-0 the servo's pulse width in us, or
//                 (ring) the pan angle in degrees, 0..359 clockwise from the front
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
#define STP_CTRL       REG(SND_BASE + 0x40)
#define STP_STAT       REG(SND_BASE + 0x44)
#define STP_POS        REG(SND_BASE + 0x48)
#define STP_TGT        REG(SND_BASE + 0x4C)
#define STP_HMAX       REG(SND_BASE + 0x64)
#define STP_ON         0x9u                // driver on, home switch active low
#define STP_HOME_UP    0xFu                // + start homing towards +
#define STP_HOME_DN    0xBu
#define COL_TRACK      0xF0Fu

static track_t trk;
static int tracker_show(void);
static void show(uint32_t extra_leds);      // fw/detect.c
static uint32_t trk_on, trk_blk, trk_heard, trk_park, trk_cam, trk_ring;
static uint32_t trk_homed;                 // ring: the whole homing sequence has finished
// ring: homing, one step of it per poll. 0 done; 1 searching + (100 degrees); 2 back at the
// start (the drive returns to tgt 0 after a failed search), searching - (187 degrees); 3
// backing off past the switch; 4 the last slow approach, from the - side, so the switch's
// width doesn't shift the front; 5 no switch: back to where it started; 6 waiting for the
// motor to stop (SW3 was flipped mid-move) before starting at 1
static uint32_t trk_home;

static int snd_moving(void) {
    return trk_ring ? (STP_STAT & 3u) != 0 : (SND_SERVO_CUR & SND_MOVING) != 0;
}
static void trk_apply(void) {
    if (trk_ring) STP_TGT = (uint32_t)track_steps(trk.pan);
    else SND_SERVO_TGT = track_pulse_us(trk.pan);
}
static void trk_home_go(uint32_t ctrl, uint32_t steps, uint32_t next) {
    STP_TGT = 0;                           // where to stay once it's found (pos becomes 0)
    STP_HMAX = steps;
    STP_CTRL = ctrl;
    trk_home = next;
}
// one step of homing once the last one has stopped; returns 1 while still homing
static int trk_homing(void) {
    if (!trk_home) return 0;
    uint32_t st = STP_STAT;
    if (st & 3u) return 1;                 // moving or homing
    int found = (st & 4u) != 0;
    switch (trk_home) {
    case 6:                                // stopped: now the position can be set
        STP_POS = 0;
        trk_home_go(STP_HOME_UP, 2700, 1);
        break;
    case 1:                                // searched +100 degrees
        if (found) { trk_home = 0; trk_homed = 1; }      // reached from the - side already
        else trk_home_go(STP_HOME_DN, 5000, 2);
        break;
    case 2:                                // searched -187 degrees from the start
        if (found) { STP_TGT = (uint32_t)-200; trk_home = 3; }
        else { STP_TGT = 0; trk_home = 5; }    // pos still counts from the start
        break;
    case 3:  trk_home_go(STP_HOME_UP, 400, 4); break;
    case 4:
        trk_homed = 1;
        trk_home = 0;
        break;
    case 5:                                // no switch: try again next time
        STP_POS = 0;
        trk_home = 0;
        break;
    }
    return 1;
}

// from the main loop: the switch, and each new sound block
static void tracker_poll(void) {
    uint32_t on = (SWITCHES >> 3) & 1;
    if (on != trk_on) {
        trk_on = on;
        trk_ring = (SND_CTRL >> 8) & 1;
        track_init(&trk, (int)trk_ring);
        trk_apply();                       // straight ahead
        if (trk_ring) {
            if (!on) trk_home = 0;
            else {
                STP_CTRL = STP_ON;
                if (!trk_homed) trk_home = 6;   // homed before: still is
            }
        } else if (on) SND_CTRL = 1;
        trk_park = !on;                    // off: drive it home first, then let go
        SND_PEAK = SND_PEAK;               // drop whatever was heard before
        trk_blk = (SND_DOA >> 8) & 0xFF;
        trk_cam = cam_on;
        if (!on) show(0);                  // the usual display again
    }
    if (!on) {
        if (trk_park && !snd_moving()) {
            if (trk_ring) STP_CTRL = 8; else SND_CTRL = 0;
            trk_park = 0;
        }
        return;
    }
    if (trk_ring && trk_homing()) {
        trk_blk = (SND_DOA >> 8) & 0xFF;   // nothing heard while homing counts
        SND_PEAK = SND_PEAK;
        if (!((SWITCHES >> 2) & 1)) tracker_show();
        return;
    }
    if (cam_on != trk_cam) { trk_cam = cam_on; trk.state = TRK_LISTEN; }
    uint32_t n = (SND_DOA >> 8) & 0xFF;
    if (n == trk_blk) return;
    uint32_t nblk = (n - trk_blk) & 0xFF;
    trk_blk = n;
    // PEAK: the loudest block since the last look (blocks heard while the motor moved are left
    // out by the hardware). Reading it also latches PEAK_POW; writing back what was read clears
    // it unless a newer block arrived in between, which then waits for the next look
    uint32_t pk = SND_PEAK, pp = SND_PEAK_POW;
    SND_PEAK = pk;
    int loud = (pk >> 31) && pp >= (1u << ((SWITCHES >> 8) & 31));
    trk_heard = (uint32_t)loud;
    int mv = snd_moving();
    if (!cam_on) track_no_camera(&trk, mv);
    if (track_sound(&trk, (int)(pk & 127), loud, mv, (int)nblk)) trk_apply();
    if (!((SWITCHES >> 2) & 1)) tracker_show();
}

// from overlay(), on each camera frame's boxes: the index of the tracked person's box, or -1
static int tracker_frame(const box_t *b, int n) {
    if (!trk_on || trk_home || !cam_on || frame_src[0] != 'c') return -1;   // camera frames only
    int p = trk.pan, i = track_frame(&trk, b, n, snd_moving());
    if (trk.pan != p) trk_apply();
    return i;
}

static uint32_t bcd4(uint32_t v);
static int tracker_show(void) {
    if (!trk_on) return 0;
    uint32_t right, snd, st = trk_home ? 0x0Bu : trk.state;     // 'b': busy homing
    if (trk_ring) {
        right = bcd4((uint32_t)(trk.pan + 7200) / 10u % 360u);     // pan > -720 degrees
        snd = (uint32_t)(trk.snd + 1800) / 400u;
    } else {
        right = bcd4(SND_SERVO_CUR & 0xFFF);
        snd = (uint32_t)(trk.snd + 900) / 200u;
    }
    SEG7_BLANK = trk_heard ? 0x10 : 0x50;
    SEG7 = st << 28 | 5u << 24 | snd << 20 | right;
    return 1;
}
