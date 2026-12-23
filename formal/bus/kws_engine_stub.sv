// formal/bus only: kws/rtl/kws_engine.sv's ports with free outputs. The bus proof is about
// kws/rtl/kws_io.sv answering every request in one cycle, which doesn't depend on what the
// feature engine produces; its FFT and RAMs would only slow the solver down. The engine itself
// is checked bit-exact against kws/model/kwsmodel.py (make -C kws test).
module kws_engine #(
    parameter HANN_INIT = "",
    parameter TW_INIT   = "",
    parameter MEL_INIT  = ""
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               en,
    input  logic               s_v,
    input  logic signed [15:0] s_x,
    output logic               out_we,
    output logic [31:0]        out_frame,
    output logic [4:0]         out_band,
    output logic [7:0]         out_val,
    output logic [31:0]        frames,
    output logic [7:0]         overruns,
    output logic [4:0]         level
);
    (* anyseq *) logic        any_we;
    (* anyseq *) logic [31:0] any_frame, any_frames;
    (* anyseq *) logic [4:0]  any_band, any_level;
    (* anyseq *) logic [7:0]  any_val, any_ovr;
    assign out_we = any_we;
    assign out_frame = any_frame;
    assign out_band = any_band;
    assign out_val = any_val;
    assign frames = any_frames;
    assign overruns = any_ovr;
    assign level = any_level;
endmodule
