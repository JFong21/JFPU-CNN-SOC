// 3D graphics unit: constants and the triangle record (docs/learn/39-3d-graphics.md,
// gfx/model/gfxmodel.py is the bit-exact reference for every number here).
package gfx_pkg;
    localparam int FB_W    = 320;         // framebuffer pixels
    localparam int FB_H    = 240;
    localparam int TILE    = 32;          // tile edge, pixels (one 1024-entry block RAM per buffer)
    localparam int TILES_X = FB_W / TILE;                 // 10
    localparam int TILES_Y = (FB_H + TILE - 1) / TILE;    // 8 (the last row is half a tile)
    localparam int ROW_WORDS = FB_W * 2 / 16;             // 128-bit DDR2 words per framebuffer row: 40
    localparam int F       = 20;          // plane fraction bits
    localparam int VW      = 40;          // plane and edge width, bits (all sums modulo 2^40)
    localparam int GUARD   = 16384;       // |X|, |Y| < GUARD (1/16 pixel) or the triangle is dropped

    // one setup record (gfx_setup -> triangle RAM -> gfx_raster), 712 bits
    typedef struct packed {
        logic [8:0]                bx0, bx1;      // bounding box, pixels, inclusive, on screen
        logic [7:0]                by0, by1;
        logic [2:0][31:0]          e0;            // edge k at pixel (0, 0), top-left bias applied
        logic [2:0][16:0]          ex, ey;        // edge k per 1/16 pixel in x, in y
        logic [3:0][VW-1:0]        p;             // Z, R, G, B at pixel (0, 0), F fraction bits
        logic [3:0][VW-1:0]        gx, gy;        // ... per 1/16 pixel in x, in y
    } tri_t;
    localparam int TRI_W = $bits(tri_t);
endpackage
