// The fabric: NX x NY tiles joined by length-1 wires, pads around the edge, and the
// configuration chain. Same architecture as efpga/flow/device.py (keep them in step: the
// tests run flow bitstreams on this RTL and compare with the design's own Verilog).
//
// Configuration: while cfg_shift is high, cfg_din enters the chain's top end and every bit moves
// one place toward bit 0; after nbits shifts the first bit sent is chain bit 0. cfg_dout is bit 0,
// so feeding it back to cfg_din rotates the chain (readback without losing it). The last NPAD
// chain bits are the pads' output enables (pad_oe): the board top drives a pin from its pad only
// when the bitstream uses it.
module ef_fabric #(
    parameter int NX = 8,
    parameter int NY = 8,
    parameter int W  = 6,
    parameter int N  = 4,
    parameter int K  = 4,
    parameter int SI = $clog2(1 + 4 * W + N),
    parameter int SO = $clog2(1 + 3 * W + N),
    parameter int TB = N * ((1 << K) + 2) + N * K * SI + 4 * W * SO,
    parameter int NPAD = 2 * (NX + NY) * W,
    parameter int NB = NX * NY * TB + NPAD
`ifdef EF_FORMAL
    , parameter logic [NB-1:0] CFG_INIT = '0      // a loaded bitstream, for the equivalence proof
`endif
) (
    input  logic            clk,
    input  logic            ce,
    input  logic            gsr,
    input  logic            ghigh,
    input  logic            cfg_shift,
    input  logic            cfg_din,
    output logic            cfg_dout,
    input  logic [NPAD-1:0] pad_in,
    output logic [NPAD-1:0] pad_out,
    output logic [NPAD-1:0] pad_oe
);
    // the chain
    logic [NB-1:0] cfg;
`ifdef EF_FORMAL
    initial cfg = CFG_INIT;
`endif
    always_ff @(posedge clk)
        if (cfg_shift) cfg <= {cfg_din, cfg[NB-1:1]};
    assign cfg_dout = cfg[0];
    assign pad_oe   = cfg[NX*NY*TB +: NPAD];

    // pad numbering (device.pad_at): side by side N, E, S, W; along x (N, S) or y (E, W); then track
    function automatic integer pad_at(input integer s, input integer x, input integer y, input integer t);
        pad_at = (s == 0 ? 0 : s == 1 ? NX * W : s == 2 ? (NX + NY) * W : (2 * NX + NY) * W)
               + ((s % 2) == 0 ? x : y) * W + t;
    endfunction

    logic [4*W-1:0] wout [NX*NY];
    logic [4*W-1:0] arr  [NX*NY];

    for (genvar y = 0; y < NY; y++) begin : g_y
        for (genvar x = 0; x < NX; x++) begin : g_x
            localparam int TI = y * NX + x;
            // arriving wires: the neighbour's wire leaving toward us, or a pad at the edge
            for (genvar u = 0; u < W; u++) begin : g_arr
                if (y < NY - 1) assign arr[TI][0*W + u] = wout[TI + NX][2*W + u];
                else            assign arr[TI][0*W + u] = pad_in[pad_at(0, x, y, u)];
                if (x < NX - 1) assign arr[TI][1*W + u] = wout[TI + 1][3*W + u];
                else            assign arr[TI][1*W + u] = pad_in[pad_at(1, x, y, u)];
                if (y > 0)      assign arr[TI][2*W + u] = wout[TI - NX][0*W + u];
                else            assign arr[TI][2*W + u] = pad_in[pad_at(2, x, y, u)];
                if (x > 0)      assign arr[TI][3*W + u] = wout[TI - 1][1*W + u];
                else            assign arr[TI][3*W + u] = pad_in[pad_at(3, x, y, u)];
                // wires leaving the grid are the output pads
                if (y == NY - 1) assign pad_out[pad_at(0, x, y, u)] = wout[TI][0*W + u];
                if (x == NX - 1) assign pad_out[pad_at(1, x, y, u)] = wout[TI][1*W + u];
                if (y == 0)      assign pad_out[pad_at(2, x, y, u)] = wout[TI][2*W + u];
                if (x == 0)      assign pad_out[pad_at(3, x, y, u)] = wout[TI][3*W + u];
            end
            ef_tile #(.W(W), .N(N), .K(K), .SI(SI), .SO(SO), .TB(TB)
`ifdef EF_FORMAL
                , .CFG_INIT(CFG_INIT[TI*TB +: TB])
`endif
            ) u_tile (
                .clk, .ce, .gsr, .ghigh,
                .cfg (cfg[TI*TB +: TB]),
                .arr (arr[TI]),
                .wout(wout[TI])
            );
        end
    end

    if ((1 << SI) <= 1 + 4 * W + N || (1 << SO) <= 1 + 3 * W + N)
        $error("ef_fabric: a mux has a power-of-two number of sources; the padding assumes fewer");
    if (NB % 8 != 0) $error("ef_fabric: the loader shifts whole bytes; NB must be a multiple of 8");
endmodule
