// The graphics demo (guide 39): a spinning, lit torus drawn by the 3D graphics unit
// (gfx/rtl/gfx_unit.sv, slot 8 of the GFX build) into two framebuffers in DDR2, shown on VGA.
//
// Per frame: the CPU rotates, lights and projects the torus's 288 vertices (fw/gfx3d.h) and
// pushes its 576 triangles; the unit drops the ones facing away, sets up the rest and draws them
// into the framebuffer that is not on screen; then that one goes on screen at the next vertical
// blank, and the next frame is drawn into the other.
//
// SW7..0 = n > 0: stop after n frames (simulation: dv/scripts/gfx_soc_test.py checks every VGA
// frame against the model); 0: spin for ever. SW8 holds the rotation still.
// Console: one line per frame with the unit's counters. 7-segment: the last render in microseconds.
#include "soc.h"
#include "gfx3d.h"

#define GFX_BASE      0x18000000u
#define GFX_CTRL      REG(GFX_BASE + 0x00)
#define GFX_STATUS    REG(GFX_BASE + 0x00)
#define GFX_CONFIG    REG(GFX_BASE + 0x04)
#define GFX_FB_BASE   REG(GFX_BASE + 0x08)
#define GFX_SCAN_BASE REG(GFX_BASE + 0x0C)
#define GFX_BG        REG(GFX_BASE + 0x10)
#define GFX_TRIS      REG(GFX_BASE + 0x14)
#define GFX_FRAMES    REG(GFX_BASE + 0x18)
#define GFX_DROPPED   REG(GFX_BASE + 0x1C)
#define GFX_PIX_IN    REG(GFX_BASE + 0x20)
#define GFX_PIX_WR    REG(GFX_BASE + 0x24)
#define GFX_R_CYCLES  REG(GFX_BASE + 0x28)
#define GFX_S_CYCLES  REG(GFX_BASE + 0x2C)
#define GFX_UNDERFLOW REG(GFX_BASE + 0x30)
#define GFX_PUSH      REG(GFX_BASE + 0x40)

#define CTRL_RENDER   0x1u
#define CTRL_CLEAR    0x2u
#define ST_BUSY       0x01u
#define ST_SETUP      0x02u
#define ST_SWAP       0x04u
#define ST_OVF        0x08u
#define ST_ROOM       0x10u
#define ST_CALIB      0x40u
#define CFG_CULL      0x1u
#define CFG_SCAN      0x2u

#define BG_COLOUR     0x10A6u                 // dark blue-grey, RGB565

static const uint32_t fb_addr[2] = {0x00000000u, 0x00040000u};   // DDR2 byte addresses
static gfx_vert_t verts[GFX_NV];

static void stat(const char *k, uint32_t v) { putc_(' '); puts_(k); putc_(' '); putdec(v); }

int main(void) {
    uint32_t n_frames = SWITCHES & 0xFFu;
    while (!(GFX_STATUS & ST_CALIB)) ;        // the DDR2 controller is ready
    GFX_CONFIG = CFG_CULL;
    GFX_BG = BG_COLOUR;
    int yaw = 0, pitch = 0;
    for (uint32_t k = 0, t = 0; n_frames == 0 || k < n_frames; k++) {
        uint32_t c0 = CYCLES;
        int32_t m[9];
        gfx_angles((int)t, &yaw, &pitch);
        if (!(SWITCHES & 0x100u)) t++;
        gfx_matrix(yaw, pitch, m);
        gfx_transform(m, verts);
        uint32_t c1 = CYCLES;

        GFX_FB_BASE = fb_addr[k & 1];
        GFX_CTRL = CTRL_CLEAR;
        for (int i = 0; i < GFX_NT; i++) {
            uint32_t w[9];
            gfx_tri_words(verts, i, w);
            while (!(GFX_STATUS & ST_ROOM)) ;
            for (int j = 0; j < 9; j++) GFX_PUSH = w[j];
        }
        uint32_t c2 = CYCLES;
        GFX_CTRL = CTRL_RENDER;
        while (GFX_STATUS & ST_BUSY) ;
        uint32_t c3 = CYCLES;

        GFX_SCAN_BASE = fb_addr[k & 1];      // on screen from the next vertical blank
        if (k == 0) GFX_CONFIG = CFG_CULL | CFG_SCAN;
        while (GFX_STATUS & ST_SWAP) ;
        SEG7 = GFX_R_CYCLES / (CLK_HZ / 1000000u);

        puts_("frame"); putdec(k);
        stat("tris", GFX_TRIS); stat("dropped", GFX_DROPPED);
        stat("pix_in", GFX_PIX_IN); stat("pix_wr", GFX_PIX_WR);
        stat("setup", GFX_S_CYCLES); stat("render", GFX_R_CYCLES);
        stat("cpu_geom", c1 - c0); stat("cpu_push", c2 - c1); stat("wait", c3 - c2);
        stat("underflow", GFX_UNDERFLOW);
        if (GFX_STATUS & ST_OVF) puts_(" OVERFLOW");
        putc_('\n');
    }
    // the last frame went on screen at the last vertical blank: let it be shown whole
    uint32_t f = GFX_FRAMES;
    while (GFX_FRAMES == f) ;
    puts_("gfx done\n");
    SCRATCH = SIM_PASS;
    for (;;) ;
}
