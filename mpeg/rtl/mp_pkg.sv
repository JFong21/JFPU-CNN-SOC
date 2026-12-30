// Shared types and sizes of the hardware MPEG-1 video decoder (mpeg/README.md).
package mp_pkg;
    localparam int MAXW = 320, MAXH = 240;          // largest picture: 20 x 15 macroblocks
    localparam int NBUF = 4;                        // frame buffers (block RAM)
    localparam int FB_AW = 17;                      // byte address in a frame buffer
    localparam int FB_BYTES = MAXW * MAXH * 3 / 2;  // 115,200: Y, then Cb, then Cr
    localparam int CB_BASE = MAXW * MAXH;           // 76,800
    localparam int CR_BASE = CB_BASE + MAXW * MAXH / 4;
    localparam int NBANK = (FB_BYTES + 4095) / 4096; // 29 block RAMs of 4096 bytes each
    localparam int FB_LAT = 4;                      // address -> read data, clocks (mp_fbuf)

    // macroblock_type flags, as mp_vlc.svh returns them
    localparam int F_QUANT = 4, F_FWD = 3, F_BWD = 2, F_PAT = 1, F_INTRA = 0;

    // one 8x8 block for the reconstruction unit (mp_recon)
    typedef struct packed {
        logic [2:0]         blk;      // 0..3 luma (raster in the macroblock), 4 Cb, 5 Cr
        logic [4:0]         mbx;
        logic [3:0]         mby;
        logic               intra;    // prediction 0 (the residual is the picture)
        logic               gray;     // prediction 128 (a missing macroblock with no reference)
        logic               fwd;      // forward prediction (from fref)
        logic               bwd;      // backward prediction (from bref); both = average
        logic signed [12:0] mvfx, mvfy, mvbx, mvby;   // luma vectors, half pels
        logic               coded;    // add the residual of coefficient buffer csel
        logic               csel;
    } rcmd_t;
endpackage
