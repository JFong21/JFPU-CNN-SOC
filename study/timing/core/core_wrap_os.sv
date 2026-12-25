// core_wrap for the core built for an operating system (run_core_os.sh): 256+256-set caches,
// IMEM_SYNC = DMEM_SYNC = 1, and MMU / A_EXT as given. Every port behind a flop, as in core_wrap.sv.
module core_wrap #(parameter MMU = 0, parameter A_EXT = 0)(
    input  logic clk, input logic rst_n, input logic si, output logic so);
    logic [200:0] sh;
    always_ff @(posedge clk) sh <= {sh[199:0], si};
    logic cyc, stb, we, tdo, ndm; logic [31:0] adr, dat; logic [3:0] sel;
    logic mv, mwe; logic [27:0] ma; logic [127:0] mwd; logic [15:0] mwbe; logic [4:0] ev;
    rv32i_core #(.IMEM_SYNC(1), .DMEM_SYNC(1), .ICACHE_SETS(256), .DCACHE_SETS(256),
                 .MMU(MMU), .A_EXT(A_EXT)) u_core (
        .clk(clk), .rst_n(rst_n), .irq_ext_i(sh[37]),
        .wb_cyc_o(cyc), .wb_stb_o(stb), .wb_we_o(we), .wb_adr_o(adr), .wb_dat_o(dat), .wb_sel_o(sel),
        .dbg_rst_n(rst_n), .jtag_tck(1'b0), .jtag_tms(1'b0), .jtag_tdi(1'b0), .jtag_tdo(tdo), .ndmreset_o(ndm),
        .wb_ack_i(sh[0]), .wb_dat_i(sh[32:1]), .wb_stall_i(sh[33]),
        .m_valid(mv), .m_ready(sh[38]), .m_we(mwe), .m_addr(ma), .m_wdata(mwd), .m_wbe(mwbe),
        .m_rvalid(sh[39]), .m_rdata({sh[167:40]}), .cache_ev(ev));
    logic [255:0] oq;
    always_ff @(posedge clk) begin
        oq <= {tdo, ndm, cyc, stb, we, adr, dat, sel, mv, mwe, ma, mwd, mwbe, ev};
        so <= ^oq;
    end
endmodule
