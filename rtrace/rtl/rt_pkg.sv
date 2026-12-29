// Shared constants and types of the ray tracer (rtrace/). Every number format and rule is
// defined by rtrace/model/rt_model.py; rt_tables.svh is generated from it.
//
//   positions, distances t     signed, 12 fraction bits (Q.12, 1/4096 m), 24 bits
//   directions, normals        signed, 16 fraction bits (Q.16, 1.0 = 65536), 18 bits
//   colours                    8 bits per channel, accumulated with 4 extra fraction bits
//   weights, reflectivity      0..256 (8 fraction bits)
package rt_pkg;
`include "rt_tables.svh"

    // what a thread does on its next trip around the ring
    typedef enum logic [1:0] {
        OP_GEN    = 2'd0,      // make the primary ray of its pixel
        OP_TEST   = 2'd1,      // test the ray against sphere `obj` and the floor
        OP_SHADE  = 2'd2,      // at the nearest hit: normal, light terms, next rays (or sky)
        OP_SHADE2 = 2'd3       // after the shadow ray: add the light to the pixel, maybe reflect
    } op_t;

    typedef logic signed [23:0] pos_t;     // Q.12
    typedef logic signed [17:0] dir_t;     // Q.16

    // one thread = one pixel being traced; this whole record travels around the ring
    typedef struct packed {
        logic        valid;    // holds a pixel
        op_t         op;
        logic        shadow;   // OP_TEST of a shadow ray (direction = the light, any hit stops)
        logic [8:0]  x;
        logic [7:0]  y;
        logic [2:0]  obj;      // sphere tested by this OP_TEST pass
        pos_t        ox, oy, oz;           // ray origin
        dir_t        dx, dy, dz;           // ray direction (after SHADE: the reflected direction)
        logic [23:0] best;     // nearest t so far (TMAX: none)
        logic [3:0]  bid;      // nearest object: 0 none, 1 floor, 2 + k sphere k (shadow: 1 hit)
        logic        ins;      // that sphere is seen from inside (normal turned to the centre)
        logic [1:0]  bounce;   // reflections so far
        logic [8:0]  w;        // weight of this ray in the pixel, 0..256
        logic [13:0] ar, ag, ab;           // colour so far, Q.4
        logic [16:0] diff;     // n.L at the hit (Q.16, >= 0)
        logic [16:0] sp;       // (r.L)^32
        logic [7:0]  br, bg, bb;           // base colour at the hit
        logic [7:0]  refl;     // reflectivity at the hit
        logic [7:0]  spec;     // specular strength at the hit
        logic [8:0]  fog;      // fade into the horizon (floor beyond 64 m), 0..256
        logic        occ;      // shadow ray blocked (or surface faces away)
    } thr_t;

    // per-frame constants every unit sees
    typedef struct packed {
        pos_t        cx, cy, cz;           // camera position
        dir_t        fx, fy, fz;           // camera forward (unit)
        dir_t        rx, ry, rz;           // right x half-pixel step (Q.24)
        dir_t        ux, uy, uz;           // up x half-pixel step (Q.24)
        dir_t        lx, ly, lz;           // direction to the sun (unit)
        logic [3:0]  nsph;                 // spheres in use (slots 0..nsph-1)
        logic [23:0] pc0, pc1;             // floor checker colours
        logic [7:0]  prefl;                // floor reflectivity
        logic [1:0]  maxb;                 // reflections per pixel
        logic        shad;                 // shadow rays on
    } frame_t;

    // one sphere slot
    typedef struct packed {
        pos_t        cx, cy, cz;
        logic [20:0] r2;                   // r^2, Q.12
        logic [17:0] ir;                   // 1/r, Q.16
        logic [23:0] col;
        logic [7:0]  refl;
        logic [7:0]  spec;
    } sph_t;
endpackage
