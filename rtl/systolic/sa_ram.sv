// Simple dual-port RAM for the systolic study (rtl/systolic).
// Port A writes; port B reads with a one-cycle registered output. LANES lanes of LW bits.
// LW = 8: one write enable per lane, which Vivado maps to the block RAM's byte enables.
// Other LW: the whole word is written with a_we[0] (the engines only write whole words of
// the int32 output RAM), so no unusual column width reaches the RAM inference.
module sa_ram #(
    parameter int LANES = 8,
    parameter int LW    = 8,
    parameter int DEPTH = 1024,
    localparam int AW   = (DEPTH > 1) ? $clog2(DEPTH) : 1
)(
    input  logic                clk,
    input  logic [LANES-1:0]    a_we,
    input  logic [AW-1:0]       a_addr,
    input  logic [LANES*LW-1:0] a_data,
    input  logic                b_en,
    input  logic [AW-1:0]       b_addr,
    output logic [LANES*LW-1:0] b_q
);
    logic [LANES*LW-1:0] mem [DEPTH];
`ifndef SYNTHESIS
`ifndef FORMAL
    initial for (int i = 0; i < DEPTH; i++) mem[i] = '0;
`endif
`endif
    if (LW == 8) begin : g_byte_we
        always_ff @(posedge clk) begin
            for (int l = 0; l < LANES; l++)
                if (a_we[l]) mem[a_addr][l*LW +: LW] <= a_data[l*LW +: LW];
        end
    end else begin : g_word_we
        always_ff @(posedge clk) if (a_we[0]) mem[a_addr] <= a_data;
    end
    always_ff @(posedge clk) if (b_en) b_q <= mem[b_addr];
endmodule
