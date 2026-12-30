// Sizes of the stereo depth engine (stereo/model/sd_model.py is the specification).
package sd_pkg;
    localparam int W     = 320;          // frame width (pixels)
    localparam int H     = 240;          // frame height (rows)
    localparam int D     = 64;           // disparities 0..63
    localparam int NB    = 62;           // census bits (9 x 7 window less the centre)
    localparam int CB    = 62;           // cost where x - d < 0
    localparam int LB    = 8;            // path cost bits
    localparam int SB    = 10;           // sum of the 4 paths
    localparam int RING  = 16;           // input rows kept (8 banks x 2)
    localparam int NBUF  = 3;            // output (disparity) buffers
    localparam int NPIX  = W * H;        // 76,800
    localparam int XB    = 9;            // column bits
    localparam int YB    = 8;            // row bits
    localparam int AB    = 17;           // frame buffer address bits
    // (P1, P2) presets by SW[12:11] (sd_model.PRESETS)
    localparam logic [7:0] P1S [4] = '{8'd4, 8'd8, 8'd16, 8'd2};
    localparam logic [7:0] P2S [4] = '{8'd32, 8'd48, 8'd120, 8'd24};
    typedef enum logic [1:0] {B_FREE, B_WR, B_DONE, B_SHOWN} bst_t;
endpackage
