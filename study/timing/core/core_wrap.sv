// OOC stand-in for nextpnr: every core port behind a flop, inputs fed by a shift chain
// from one pin, outputs XOR-folded into one pin. Only reg2reg paths matter.
module core_wrap #(parameter IMEM_SYNC = 1, parameter DMEM_SYNC = 1)(
    input  logic clk, input logic rst_n, input logic si, output logic so);
    logic [34:0] sh;
    always_ff @(posedge clk) sh <= {sh[33:0], si};
    logic cyc, stb, we; logic [31:0] adr, dat; logic [3:0] sel;
    rv32i_core #(.IMEM_SYNC(IMEM_SYNC), .DMEM_SYNC(DMEM_SYNC)) u_core (
        .clk(clk), .rst_n(rst_n), `IRQ
        .wb_cyc_o(cyc), .wb_stb_o(stb), .wb_we_o(we), .wb_adr_o(adr), .wb_dat_o(dat), .wb_sel_o(sel),
        .wb_ack_i(sh[0]), .wb_dat_i(sh[32:1]), .wb_stall_i(sh[33]));
    logic [70:0] oq;
    always_ff @(posedge clk) begin oq <= {cyc, stb, we, adr, dat, sel}; so <= ^oq; end
endmodule
