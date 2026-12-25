// The graphics demo's geometry (guide 39): rotate the torus of fw/gfx_mesh.h, light every vertex,
// project it to the screen and pack each triangle into the 9 words the graphics unit takes.
// Whole numbers only, no division by zero, no overflow and no shift of a negative number left,
// so the RISC-V build (fw/gfx.c) and the host build (gfx/model/geom_host.c) agree exactly: the
// host's words go through gfx/model/gfxmodel.py to the pixels the SoC must show.
#pragma once
#include <stdint.h>
#include "gfx_mesh.h"

#define GFX_FOCAL  250            // pixels
#define GFX_DIST   819            // the torus's centre, Q8 (3.2) in front of the eye
#define GFX_CX     (160 * 16 + 8) // the screen centre, 1/16 pixel
#define GFX_CY     (120 * 16 + 8)
// depth: z16 = A - B / z (z view distance, Q8), linear in screen space like the planes the unit
// interpolates; 0 at z = 1.0 (256), 65535 at z = 6.0 (1536)
#define GFX_ZA     78643
#define GFX_ZB     20132659

typedef struct {
    int32_t  x, y;                // screen, 1/16 pixel
    uint32_t z;                   // depth, 16 bits
    uint32_t rgb;                 // 0x00RRGGBB
} gfx_vert_t;

static inline int32_t gfx_sin(int a) { return GFX_SIN[a & 255]; }
static inline int32_t gfx_cos(int a) { return GFX_SIN[(a + 64) & 255]; }

// m = Rx(pitch) * Ry(yaw), Q14 (angles in 1/256 turn)
static void gfx_matrix(int yaw, int pitch, int32_t m[9]) {
    int32_t sa = gfx_sin(yaw), ca = gfx_cos(yaw), sb = gfx_sin(pitch), cb = gfx_cos(pitch);
    m[0] = ca;                  m[1] = 0;   m[2] = sa;
    m[3] = (sb * sa) / 16384;   m[4] = cb;  m[5] = -(sb * ca) / 16384;
    m[6] = -(cb * sa) / 16384;  m[7] = sb;  m[8] = (cb * ca) / 16384;
}

static inline int32_t gfx_dot(const int32_t m[3], int32_t x, int32_t y, int32_t z) {
    return (m[0] * x + m[1] * y + m[2] * z) / 16384;
}

static inline uint32_t gfx_sat8(int32_t v) { return v < 0 ? 0u : v > 255 ? 255u : (uint32_t)v; }

// every vertex: rotated position and normal, Blinn-Phong light (ambient + diffuse + a white
// highlight), perspective projection
static void gfx_transform(const int32_t m[9], gfx_vert_t *out) {
    for (int i = 0; i < GFX_NV; i++) {
        const int16_t *v = GFX_VERT[i];
        int32_t x = gfx_dot(m, v[0], v[1], v[2]);
        int32_t y = gfx_dot(m + 3, v[0], v[1], v[2]);
        int32_t z = gfx_dot(m + 6, v[0], v[1], v[2]) + GFX_DIST;
        int32_t nx = gfx_dot(m, v[3], v[4], v[5]);
        int32_t ny = gfx_dot(m + 3, v[3], v[4], v[5]);
        int32_t nz = gfx_dot(m + 6, v[3], v[4], v[5]);
        out[i].x = GFX_CX + x * (GFX_FOCAL * 16) / z;
        out[i].y = GFX_CY + y * (GFX_FOCAL * 16) / z;
        int32_t d = GFX_ZA - GFX_ZB / z;
        out[i].z = d < 0 ? 0u : d > 65534 ? 65534u : (uint32_t)d;

        int32_t diff = (nx * GFX_LIGHT[0] + ny * GFX_LIGHT[1] + nz * GFX_LIGHT[2]) / 16384;
        int32_t spec = (nx * GFX_HALF[0] + ny * GFX_HALF[1] + nz * GFX_HALF[2]) / 16384;
        if (diff < 0) diff = 0;
        if (spec < 0) spec = 0;
        for (int k = 0; k < 5; k++) spec = spec * spec / 16384;      // ^32
        int32_t lum = 2949 + 13435 * diff / 16384;                      // 0.18 + 0.82 diffuse
        int32_t hi = spec * 210 / 16384;
        uint32_t c = GFX_RGB[i];
        out[i].rgb = gfx_sat8((int32_t)(c >> 16) * lum / 16384 + hi) << 16 |
                     gfx_sat8((int32_t)((c >> 8) & 255) * lum / 16384 + hi) << 8 |
                     gfx_sat8((int32_t)(c & 255) * lum / 16384 + hi);
    }
}

// the 9 words of triangle t (gfxmodel.py: {Y, X}, Z, RGB per vertex)
static void gfx_tri_words(const gfx_vert_t *vs, int t, uint32_t w[9]) {
    for (int k = 0; k < 3; k++) {
        const gfx_vert_t *v = &vs[GFX_TRI[t][k]];
        w[3 * k]     = ((uint32_t)v->y << 16) | ((uint32_t)v->x & 0xFFFFu);
        w[3 * k + 1] = v->z;
        w[3 * k + 2] = v->rgb;
    }
}

// the demo's angles for frame k
static inline void gfx_angles(int k, int *yaw, int *pitch) {
    *yaw = 3 * k;
    *pitch = 40 + 2 * k;
}
