// Formal harness for accel_top (BIG=0): the CSR block keeps its promises to software
// and to the engine.
//
// The solver drives all five bus ports freely (one strobe at a time, as soc_bus does).
//
// Proved:
//   p_cfg_frozen  no config register changes while the accelerator is locked (BUSY, or
//                 a START in flight): accel_engine's "config is stable" assumption
//   p_start_idle  the engine only ever sees START while idle
//   p_status_live between an accepted START and the end of its run, a STATUS read never
//                 returns 0 (neither BUSY nor DONE), so a poll loop can't stop early or
//                 spin forever on a stale value (this was a real bug once, see dv/)
//   p_done_sticky DONE, once seen, stays readable until the next START or SOFT_RST
//   p_ack         every port acks exactly the cycle after its strobe
//   p_load_drained the engine's LOAD contract holds here too, with SOFT_RST and START
//                 coming from real CSR writes (bmc task: from reset, 40 cycles)
module accel_top_formal (
    input logic        clk,
    input logic        rst_n,
    input logic        we,
    input logic [31:0] adr,
    input logic [31:0] dat_w,
    input logic [3:0]  sel,
    input logic        csr_stb, act0_stb, act1_stb, wbuf_stb, bias_stb
);
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume(!rst_n);
    always @(*) assume($onehot0({csr_stb, act0_stb, act1_stb, wbuf_stb, bias_stb}));

    logic csr_ack, act0_ack, act1_ack, wbuf_ack, bias_ack, busy;
    logic [31:0] csr_dat, act0_dat, act1_dat, wbuf_dat, bias_dat;
    accel_top #(.BIG(0), .COLS(8)) dut (
        .clk(clk), .rst_n(rst_n), .we(we), .adr(adr), .dat_w(dat_w), .sel(sel),
        .csr_stb(csr_stb), .csr_ack(csr_ack), .csr_dat(csr_dat),
        .act0_stb(act0_stb), .act0_ack(act0_ack), .act0_dat(act0_dat),
        .act1_stb(act1_stb), .act1_ack(act1_ack), .act1_dat(act1_dat),
        .wbuf_stb(wbuf_stb), .wbuf_ack(wbuf_ack), .wbuf_dat(wbuf_dat),
        .bias_stb(bias_stb), .bias_ack(bias_ack), .bias_dat(bias_dat),
        .busy(busy)
    );

    // ---- history -----------------------------------------------------------------------
    logic        rst_q;
    logic [4:0]  stb_q;
    logic        locked_q;
    logic [223:0] cfg_q;
    logic [223:0] cfg_now;
    assign cfg_now = {dut.shape_in, dut.shape_k, dut.mode, dut.w_base, dut.b_base, dut.req_m, dut.req_cfg};
    logic status_rd_q;                     // last cycle was a STATUS read
    always @(posedge clk) begin
        rst_q       <= rst_n;
        stb_q       <= {csr_stb, act0_stb, act1_stb, wbuf_stb, bias_stb};
        locked_q    <= dut.locked;
        cfg_q       <= cfg_now;
        status_rd_q <= csr_stb && !we && adr[7:2] == 6'h01;
    end

    // a run is pending from the cycle START reaches the engine until DONE is readable
    logic pending, done_seen;
    logic clr_q;                           // a START or SOFT_RST was taking effect last cycle
    always @(posedge clk) clr_q <= dut.start || dut.soft_rst;
    always @(posedge clk) begin
        if (!rst_n) begin
            pending   <= 1'b0;
            done_seen <= 1'b0;
        end else begin
            if (dut.eng_done || dut.soft_rst) pending <= 1'b0;
            if (dut.start) pending <= 1'b1;
            if (status_rd_q && csr_dat[1] && !clr_q) done_seen <= 1'b1;   // a read racing a SOFT_RST shows the old DONE
            if (dut.start || dut.soft_rst) done_seen <= 1'b0;
        end
    end

    always @(*) begin
        if (rst_n && rst_q && !init) begin
            if (locked_q) p_cfg_frozen: assert(cfg_now == cfg_q);
            if (dut.start) p_start_idle: assert(!busy);
            if (status_rd_q && (pending || dut.start)) p_status_live: assert(csr_dat[1:0] != 2'b00);
            if (status_rd_q && done_seen && !dut.start && !dut.soft_rst) p_done_sticky: assert(csr_dat[1]);
            p_ack: assert({csr_ack, act0_ack, act1_ack, wbuf_ack, bias_ack} == stb_q);
            // helpers
            h_pending: assert(!busy || pending);
            h_pending2: assert(!pending || busy || dut.eng_done);
            h_done:     assert(!done_seen || dut.done_st);
        end
    end

`ifdef LOAD_CHECK
    // the engine's LOAD contract, with START and SOFT_RST from real bus writes
    localparam int ARRAY_LAT = 16;
    logic [ARRAY_LAT-1:0] fed;
    logic [5:0] age = 0;
    always @(posedge clk) begin
        fed <= {fed[ARRAY_LAT-2:0], (dut.u_engine.edge_act != 0) || (dut.u_engine.edge_wt != 0)};
        if (age != 6'h3f) age <= age + 1'b1;
    end
    always @(*) if (rst_n && dut.u_engine.load && age > 6'(ARRAY_LAT))
        p_load_drained: assert(fed[ARRAY_LAT-3:0] == 0);
`endif

    always @(*) c_run: cover(rst_n && !init && dut.eng_done && !dut.eng_err);
endmodule
