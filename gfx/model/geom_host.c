// Host build of the graphics demo's geometry (fw/gfx3d.h, the very code fw/gfx.c runs on the
// RISC-V core): prints the triangle words the firmware pushes for frames 0..N-1, one frame per
// line ("F <k>"), then 9 hex words per triangle line. gfx/dv/gfx_soc_test.py feeds them to
// gfxmodel.py for the pixels the SoC must put on the VGA pins.
//   cc -O2 -I../../fw geom_host.c -o geom_host && ./geom_host 3
#include <stdio.h>
#include <stdlib.h>
#include "gfx3d.h"

static gfx_vert_t verts[GFX_NV];

int main(int argc, char **argv) {
    int n = argc > 1 ? atoi(argv[1]) : 1;
    for (int k = 0; k < n; k++) {
        int32_t m[9];
        int yaw, pitch;
        gfx_angles(k, &yaw, &pitch);
        gfx_matrix(yaw, pitch, m);
        gfx_transform(m, verts);
        printf("F %d\n", k);
        for (int t = 0; t < GFX_NT; t++) {
            uint32_t w[9];
            gfx_tri_words(verts, t, w);
            for (int j = 0; j < 9; j++) printf("%08x%c", w[j], j == 8 ? '\n' : ' ');
        }
    }
    return 0;
}
