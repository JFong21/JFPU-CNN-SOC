// Sizes and constants of the hardware video stabilizer (stab/). The same numbers are in the
// bit-exact model, stab/model/vs_model.py, which is the specification.
package vs_pkg;
    localparam int W = 320, H = 240;          // the frame
    localparam int YWPR = W / 8;              // 64-bit luma words a row (8 pixels each)
    localparam int YWORDS = YWPR * H;         // 9600
    localparam int CWORDS = (W / 2) * (H / 2);// 19200 chroma words {Cr, Cb}
    localparam int HW = 160, HH = 120;        // the half-size luma picture (MATCH, DETECT)
    localparam int HWPR = HW / 8;             // 20 words a row
    localparam int HWORDS = HWPR * HH;        // 2400
    localparam int CELL = 20, GX = 8, GY = 6, NF = 48;
    localparam int HMIN_X = 4, HMAX_X = 155, HMIN_Y = 4, HMAX_Y = 115;
    localparam int R1 = 12, R2 = 2;
    localparam logic signed [39:0] RTHR = 40'sd512;   // 2^14 found no corners in low-contrast scenes
    localparam int SAD2MAX = 16 * 16 * 32;
    localparam int K = 64;
    localparam int DMIN = (24 * 16) * (24 * 16);
    localparam int THR2 = (2 * 16) * (2 * 16);
    localparam int MININL = 6;
    localparam int MCLAMP = 8192;
    localparam int F = 8;
    localparam int MARGIN_T = 24 * 16, MARGIN_TY = 18 * 16, MARGIN_R = 3277;
    localparam int VMAX = 1 << 24;
    localparam int ZOOM_IN = 57344;
    localparam logic [31:0] SEED = 32'h2545F491;
    localparam int TPF = 40;                  // template words a feature: 8 (8x8 half) + 32 (16x16 full)
    localparam int FB_LAT = 3;                // frame buffer read latency (vs_fbuf)
    localparam int NBUF = 3;

    // a frame buffer's role (vs_bufctl)
    typedef enum logic [2:0] {B_FREE, B_WR, B_FULL, B_PROC, B_DONE, B_SHOWN} bst_t;

    // the motion / correction of a frame: shift x, y (1/16 pixel), rotation, zoom (1/65536)
    typedef struct packed {
        logic signed [15:0] tx;
        logic signed [15:0] ty;
        logic signed [15:0] r;
        logic signed [15:0] z;
    } corr_t;
endpackage
