// formal/bus only: voice/rtl/vd_core.sv's ports with free outputs. The bus proof is about
// rtl/sar_io.sv answering every request in one cycle, which doesn't depend on what the voice
// detector reads back; its ~110 kbit of RAM would only slow the solver down. The detector
// itself is checked bit-exact against voice/model/vdmodel.py (make -C voice test).
module vd_core (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        in_v,
    input  logic [2:0]  in_ch,
    input  logic signed [15:0] in_y,
    input  logic        wr,
    input  logic [6:0]  adr,
    input  logic [31:0] dat_w,
    output logic [31:0] rd_dat,
    output logic        frame_done,
    output logic        s12_done
);
    (* anyseq *) logic [31:0] any_dat;
    (* anyseq *) logic        any_fd, any_s12;
    assign rd_dat = any_dat;
    assign frame_done = any_fd;
    assign s12_done = any_s12;
endmodule
