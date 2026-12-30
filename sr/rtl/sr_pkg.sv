// Sizes of the neural-network upscaler (sr/). The same numbers are in the bit-exact model,
// sr/model/sr_model.py, which is the specification.
package sr_pkg;
    localparam int W = 160, H = 120;          // the LR frame (input)
    localparam int CW = W / 2, CH = H / 2;    // its chroma
    localparam int HW = 2 * W, HH = 2 * H;    // the HR frame (output)
    localparam int NPAIR = H / 2;             // line pairs a frame
    localparam int PAIR_BYTES = 2 * W + 2 * CW;   // 480
    localparam int YWORDS = W * H;            // 19200 luma bytes
    localparam int CWORDS = CW * CH;          // 4800 chroma words {Cr, Cb}
    localparam int RWORDS = HW * HH / 2;      // 38400 residual words (2 x 9 bits)
    localparam int FB_LAT = 3;                // frame buffer read latency (sr_fbuf)
    localparam int C = 16;                    // the network's width
    localparam int EDGE = 2;                  // LR pixels a side with a 0 residual (bicubic only)
    // the requant shifts (sr_model.load_params()['sh'], written by sr/ml/quantize.py)
`include "sr_shifts.svh"
endpackage
