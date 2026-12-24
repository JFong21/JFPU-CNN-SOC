// OOC stand-in for nextpnr: every core port behind a flop, inputs fed by a shift chain
// from one pin, outputs XOR-folded into one pin. Only reg2reg paths matter.
// DEBUG = 1 builds the core's JTAG debug module too (its pins on the same chain), on a core
// that has one (run_core.sh passes the ports only then, like the interrupt line).
module core_wrap #(parameter IMEM_SYNC = 1, parameter DMEM_SYNC = 1)(
    input  logic clk, input logic rst_n, input logic si, output logic so);
    logic [37:0] sh;
    always_ff @(posedge clk) sh <= {sh[36:0], si};
    logic cyc, stb, we, tdo, ndm; logic [31:0] adr, dat; logic [3:0] sel;
    rv32i_core #(.IMEM_SYNC(IMEM_SYNC), .DMEM_SYNC(DMEM_SYNC) `DBGPARAM) u_core (
        .clk(clk), .rst_n(rst_n), `IRQ
        .wb_cyc_o(cyc), .wb_stb_o(stb), .wb_we_o(we), .wb_adr_o(adr), .wb_dat_o(dat), .wb_sel_o(sel),
        `DBGP
        .wb_ack_i(sh[0]), .wb_dat_i(sh[32:1]), .wb_stall_i(sh[33]));
    `ifndef HAS_DBG
    assign tdo = 1'b0; assign ndm = 1'b0;
    `endif
    logic [72:0] oq;
    always_ff @(posedge clk) begin oq <= {tdo, ndm, cyc, stb, we, adr, dat, sel}; so <= ^oq; end
endmodule
