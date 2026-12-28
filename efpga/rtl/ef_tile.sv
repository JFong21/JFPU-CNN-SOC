// One tile of the fabric: N basic logic elements (a 4-input LUT and a flip-flop each), the BLE
// input muxes and the muxes that drive the tile's outgoing wires. The configuration bits come
// in from the chain in ef_fabric; their layout is efpga/flow/device.py's (the docstring there).
//
// arr  : wires arriving at this tile, index s*W+u = from side s (0 N, 1 E, 2 S, 3 W), track u
// wout : wires leaving this tile,     index d*W+t = toward side d, track t
//
// ghigh holds every wire and BLE output at 0 while the configuration is being shifted in, so a
// half-loaded configuration can't make a ring that oscillates (Xilinx parts do the same with
// their GHIGH signal). gsr loads every flip-flop with its init bit.
module ef_tile #(
    parameter int W  = 6,
    parameter int N  = 4,
    parameter int K  = 4,
    parameter int SI = 5,
    parameter int SO = 5,
    parameter int TB = N * ((1 << K) + 2) + N * K * SI + 4 * W * SO
`ifdef EF_FORMAL
    , parameter logic [TB-1:0] CFG_INIT = '0      // formal/efprove: this tile's configuration
`endif
) (
    input  logic            clk,
    input  logic            ce,          // fabric clock enable (one host clock in div)
    input  logic            gsr,
    input  logic            ghigh,
    input  logic [TB-1:0]   cfg,
    input  logic [4*W-1:0]  arr,
    output logic [4*W-1:0]  wout
);
    localparam int BB = (1 << K) + 2;            // bits per BLE
    localparam int MI = 1 + 4 * W + N;            // input mux sources
    localparam int MO = 1 + 3 * W + N;            // output wire mux sources
    localparam int OFF_I = N * BB;
    localparam int OFF_O = OFF_I + N * K * SI;

    logic [N-1:0] bo;                             // BLE outputs

    // input mux sources: 0 = constant 0, then the arriving wires, then the tile's BLE outputs;
    // selects past the last source read 0
    logic [(1 << SI)-1:0] isrc;
    assign isrc = {{((1 << SI) - MI){1'b0}}, bo, arr, 1'b0};

    for (genvar k = 0; k < N; k++) begin : g_ble
        logic [K-1:0]          a;
        logic [(1 << K)-1:0]   table_;
        logic                  ff_en, init, lut, q;
        assign table_ = cfg[k*BB +: (1 << K)];
        assign ff_en  = cfg[k*BB + (1 << K)];
        assign init   = cfg[k*BB + (1 << K) + 1];
        for (genvar j = 0; j < K; j++) begin : g_in
            assign a[j] = isrc[cfg[OFF_I + (k*K + j)*SI +: SI]];
        end
        assign lut = table_[a];
`ifdef EF_FORMAL
        initial q = CFG_INIT[k*BB + (1 << K) + 1];   // as the global set/reset at DONE leaves it
`endif
        always_ff @(posedge clk)
            if (gsr)     q <= init;
            else if (ce) q <= lut;
        assign bo[k] = !ghigh && (ff_en ? q : lut);
    end

    // output wire muxes: the wire leaving toward side d can take any track arriving from the
    // three other sides (no U-turns) or a BLE output
    for (genvar d = 0; d < 4; d++) begin : g_side
        logic [(1 << SO)-1:0] osrc;
        assign osrc = {{((1 << SO) - MO){1'b0}}, bo,
                       arr[((d + 3) % 4)*W +: W], arr[((d + 2) % 4)*W +: W], arr[((d + 1) % 4)*W +: W], 1'b0};
        for (genvar t = 0; t < W; t++) begin : g_trk
            assign wout[d*W + t] = !ghigh && osrc[cfg[OFF_O + (d*W + t)*SO +: SO]];
        end
    end
endmodule
