// Timing wrapper for the open-source estimate (scripts/est.sh): one ef_tile with flip-flops on
// every input and output, so depth.py's register-to-register paths are the tile's own delays:
//   arr_q -> wout_q        a wire hop (output wire mux)
//   arr_q -> g_ble[k].q    BLE input mux + LUT + flip-flop D
//   g_ble[k].q -> wout_q   BLE output onto a wire
module ef_tile_est #(parameter int W = 6, parameter int N = 4) (
    input  logic          clk,
    input  logic          ce, gsr, ghigh,
    input  logic          cfg_in,
    input  logic [4*W-1:0] arr,
    output logic [4*W-1:0] wout
);
    localparam int SI = $clog2(1 + 4 * W + N), SO = $clog2(1 + 3 * W + N);
    localparam int TB = N * 18 + N * 4 * SI + 4 * W * SO;
    logic [TB-1:0] cfg;
    logic [4*W-1:0] arr_q, w;
    always_ff @(posedge clk) begin
        cfg   <= {cfg_in, cfg[TB-1:1]};
        arr_q <= arr;
        wout  <= w;
    end
    ef_tile #(.W(W), .N(N), .K(4), .SI(SI), .SO(SO), .TB(TB)) u_tile (
        .clk, .ce, .gsr, .ghigh, .cfg, .arr(arr_q), .wout(w));
endmodule
