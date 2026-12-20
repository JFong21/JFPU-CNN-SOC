// Sound-tracking camera: turn towards a sound, then keep the person in the middle of the picture.
// Integer only and no MMIO, so fw/test_tracker.py builds it for the PC and runs it in a closed
// loop against a simulated room (a servo, a camera, people, claps and motor noise).
//
// The hardware (rtl/snd_track.sv): eight mics fixed to the base give, every 42 ms block, the
// loudest beam and its power; a motor turns the camera, with its speed limited in hardware.
// Because the mics don't turn, a beam's angle and the pan angle are the same thing: a
// direction in the room. Angles here are in tenths of a degree. Two builds:
//   line  the mics in a row: 37 beams, -90..+90 degrees in 5-degree steps; a hobby servo,
//         pan -81..+81 degrees.
//   ring  the mics on a circle: 72 beams all the way round (-180..+175); a stepper motor,
//         pan -270..+270 degrees: the camera's cable winds up, so it can't spin for ever.
//         Pan is "unwound": +200 and -160 face the same way, but the cable differs. A sound
//         at direction a is reached by the shorter turn if that stays inside the limit, else
//         the long way round. A person walking round and round is followed to the limit,
//         then the camera unwinds a whole turn (a SLEW) and finds them again.
//
//   LISTEN --loud sound--> SLEW --servo stopped, picture settled--> LOOK --person--> TRACK
//     ^                     ^                                        |  ^             |
//     |                     +--- loud sound outside the picture -----+  +--- lost ----+
//     +----------------------------- nobody for TRK_LOOK_FRAMES --------+
//
// LISTEN  the camera holds still; a sound louder than the threshold, more than TRK_SND_DEAD
//         away, swings it there (SLEW). One nearer than that just starts a LOOK.
// SLEW    the servo is moving. Sound is ignored while it moves and for TRK_MUTE blocks after
//         (the mics hear the motor), and frames are ignored until TRK_SETTLE frames after it
//         stops (they were captured while turning, or before).
// LOOK    the detector looks for a person: the box nearest the middle is locked on (TRACK).
//         A loud sound outside the picture swings the camera again; after TRK_LOOK_FRAMES
//         frames with nobody, back to LISTEN (the camera stays where it is).
// TRACK   every settled frame, the locked person's box (the one nearest where it was) is
//         centred: the pan moves by TRK_GAIN of the error, if the error is more than TRK_DEAD
//         pixels. Sounds are ignored: the person is the target now. After TRK_LOST frames
//         without them, LOOK again.
#pragma once
#include <stdint.h>
#include "boxes.h"

#define TRK_LISTEN 0
#define TRK_SLEW   1
#define TRK_LOOK   2
#define TRK_TRACK  3

#define TRK_FRAME_W     160
#define TRK_HFOV        500     // the camera's horizontal field of view, tenths of a degree
#define TRK_PAN_MAX     810     // line: +-81 degrees, the servo's 600..2400 us window (snd_track LIM)
#define TRK_PAN_MAX_RING 2700   // ring: +-270 degrees of cable wrap (snd_track STP_LO/HI)
#define TRK_SND_DEAD    50      // LISTEN: a sound this close to where we point needs no swing
#define TRK_MUTE        2       // blocks of sound ignored after the servo stops (84 ms)
#define TRK_SETTLE      2       // frames ignored after the servo stops
#define TRK_LOOK_FRAMES 30      // frames with nobody before LOOK gives up (~2 s)
#define TRK_LOST        8       // frames a tracked person may vanish for
#define TRK_DEAD        6       // pixels off centre that need no correction
#define TRK_GATE        48      // pixels the locked person may move between frames
#define TRK_UNWIND_LEAD 150     // ring: an unwind aims this far ahead of the person
// pixels -> tenths of a degree is TRK_HFOV / TRK_FRAME_W = 3.125; correct 3/4 of the error
// (the frame is one frame old by the time it's decoded, so a full correction overshoots)
#define TRK_GAIN_NUM    75      // 3.125 * 0.75 = 2.34 = 75 / 32
#define TRK_GAIN_SHIFT  5
// +1: a longer pulse turns the camera towards + angles (the mic array's right, mic 7's side).
// If it turns away from sounds on the real build, make this -1 (or turn the servo over)
#ifndef TRK_SERVO_DIR
#define TRK_SERVO_DIR   1
#endif
// the same for the stepper: +1 when DIR high turns the camera towards + (clockwise from above)
#ifndef TRK_STEP_DIR
#define TRK_STEP_DIR    1
#endif

typedef struct {
    uint8_t ring;                // the circular mic array and the stepper
    uint8_t state;
    uint8_t settle;              // frames still to skip after the servo stopped
    uint8_t mute;                // sound blocks still to skip after the servo stopped
    uint8_t miss;                // frames without a person (LOOK, TRACK)
    uint8_t was_moving;
    int16_t pan;                 // commanded direction, tenths of a degree
    int16_t lock_x;              // locked person's centre in the frame, pixels
    int16_t snd;                 // last loud sound's direction
    uint16_t swings;             // sound-driven swings so far
    uint16_t unwinds;            // ring: whole turns back to free the cable
    int16_t pan_max;
} track_t;

static int trk_abs(int v) { return v < 0 ? -v : v; }
static int trk_clamp(const track_t *t, int v) {
    return v > t->pan_max ? t->pan_max : v < -t->pan_max ? -t->pan_max : v;
}
// ring: an angle difference folded into -180..+180 degrees (the shorter way round)
static int trk_wrap(const track_t *t, int d) {
    if (t->ring) {
        while (d >= 1800) d -= 3600;
        while (d < -1800) d += 3600;
    }
    return d;
}

static void track_init(track_t *t, int ring) {
    t->ring = (uint8_t)ring;
    t->pan_max = ring ? TRK_PAN_MAX_RING : TRK_PAN_MAX;
    t->unwinds = 0;
    t->state = TRK_LISTEN;
    t->settle = t->mute = t->miss = t->was_moving = 0;
    t->pan = 0;
    t->lock_x = TRK_FRAME_W / 2;
    t->snd = 0;
    t->swings = 0;
}

// beam -> tenths of a degree: line 0..36 = -90..+90, ring 0..71 = -180..+175
static int track_beam_angle(const track_t *t, int beam) { return (t->ring ? -1800 : -900) + 50 * beam; }

// where to pan to face direction ang: line, as far as the servo goes; ring, the shorter turn
// unless that winds the cable past the limit, then the other way round
static int track_aim(const track_t *t, int ang) {
    if (!t->ring) return trk_clamp(t, ang);
    int p = t->pan + trk_wrap(t, ang - t->pan);
    if (p > t->pan_max) p -= 3600;
    if (p < -t->pan_max) p += 3600;
    return p;
}

// ring: pan (tenths of a degree) -> stepper position, 9600 microsteps per turn of the camera
// (200-step motor, 16 microsteps, 20:60 belt): 8/3 per tenth, rounded half away from zero
static int32_t track_steps(int pan) {
    int32_t s = (int32_t)((uint32_t)(trk_abs(pan) * 8 + 1) / 3u);
    return TRK_STEP_DIR * (pan < 0 ? -s : s);
}

// pan (tenths of a degree) -> servo pulse, us: 1500 straight ahead, 1000 us per 90 degrees
// (rounded half away from zero, so -81 degrees is 600 us exactly, like +81 is 2400)
static uint32_t track_pulse_us(int pan) {
    int d = (trk_abs(pan) * 1138 + 512) >> 10;
    return (uint32_t)(1500 + TRK_SERVO_DIR * (pan < 0 ? -d : d));
}

// the servo's state, once per sound block and per frame: 'moving' is snd_track's moving bit
static void track_servo(track_t *t, int moving) {
    if (moving) {
        t->settle = TRK_SETTLE;
        t->mute = TRK_MUTE;
    }
    t->was_moving = (uint8_t)moving;
}

static void track_swing(track_t *t, int ang) {
    t->pan = (int16_t)track_aim(t, ang);
    t->state = TRK_SLEW;
    t->settle = TRK_SETTLE;       // until the servo reports moving, nothing has been seen yet
    t->mute = TRK_MUTE;
    t->swings++;
}

// One look at the sound: the loudest beam over the nblk blocks since the last call, and
// whether it was loud (power at or above the threshold). Returns 1 if the pan target changed.
static int track_sound(track_t *t, int beam, int loud, int moving, int nblk) {
    track_servo(t, moving);
    if (moving) return 0;
    if (t->mute) { t->mute = (uint8_t)(t->mute > nblk ? t->mute - nblk : 0); return 0; }
    if (!loud || t->state == TRK_TRACK || t->state == TRK_SLEW) return 0;
    int ang = track_beam_angle(t, beam);
    t->snd = (int16_t)ang;
    int off = trk_abs(trk_wrap(t, ang - t->pan));
    if (t->state == TRK_LISTEN && off <= TRK_SND_DEAD) {
        t->state = TRK_LOOK;      // it's already in front of the camera
        t->miss = 0;
        return 0;
    }
    if (t->state == TRK_LOOK && off <= TRK_HFOV / 2) return 0;   // in the picture: keep looking
    track_swing(t, ang);
    return 1;
}

// Without a camera there are no frames to finish a SLEW, LOOK or TRACK: once the servo has
// stopped and the motor's echo is over, listen again. Call before track_sound.
static void track_no_camera(track_t *t, int moving) {
    if (!moving && !t->mute) t->state = TRK_LISTEN;
}

// the box nearest x (centres in pixels), or -1
static int track_nearest(const box_t *b, int n, int x, int gate) {
    int best = -1, bd = gate + 1;
    for (int i = 0; i < n; i++) {
        int d = trk_abs(((b[i].x0 + b[i].x1) >> 1) - x);
        if (d < bd) { bd = d; best = i; }
    }
    return best;
}

// One decoded frame. Returns the index of the locked person's box (-1 if none) so the overlay
// can mark it; t->pan may have moved (the caller writes the servo target).
static int track_frame(track_t *t, const box_t *b, int n, int moving) {
    track_servo(t, moving);
    if (moving) return -1;
    if (t->settle) { t->settle--; return -1; }
    if (t->state == TRK_SLEW) {
        t->state = TRK_LOOK;
        t->miss = 0;
    }
    if (t->state == TRK_LISTEN) return -1;
    if (t->state == TRK_LOOK) {
        int i = track_nearest(b, n, TRK_FRAME_W / 2, TRK_FRAME_W);
        if (i < 0) {
            if (++t->miss >= TRK_LOOK_FRAMES) t->state = TRK_LISTEN;
            return -1;
        }
        t->state = TRK_TRACK;
        t->lock_x = (int16_t)((b[i].x0 + b[i].x1) >> 1);
    }
    int i = track_nearest(b, n, t->lock_x, TRK_GATE);
    if (i < 0) {
        if (++t->miss >= TRK_LOST) { t->state = TRK_LOOK; t->miss = 0; }
        return -1;
    }
    t->miss = 0;
    int cx = (b[i].x0 + b[i].x1) >> 1, err = cx - TRK_FRAME_W / 2;
    t->lock_x = (int16_t)cx;
    if (trk_abs(err) > TRK_DEAD) {
        int np = t->pan + ((err * TRK_GAIN_NUM) >> TRK_GAIN_SHIFT);
        if (t->ring && trk_abs(np) > t->pan_max) {
            // the cable is wound up: a whole turn back to the same direction, then find
            // them again (they're still in front, near the middle)
            // aim a little ahead: they keep walking while it turns (~1.2 s at 360 deg/s)
            t->pan = (int16_t)(np > 0 ? np - 3600 + TRK_UNWIND_LEAD : np + 3600 - TRK_UNWIND_LEAD);
            t->state = TRK_SLEW;
            t->settle = TRK_SETTLE;
            t->mute = TRK_MUTE;
            t->unwinds++;
            return -1;
        }
        np = trk_clamp(t, np);
        if (np != t->pan) {
            t->pan = (int16_t)np;
            t->lock_x = TRK_FRAME_W / 2;      // where they should be once we've turned
            t->settle = TRK_SETTLE;
        }
    }
    return i;
}
