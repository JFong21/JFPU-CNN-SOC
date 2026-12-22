// Dual-clock FIFO: Gray-coded pointers, each crossed through a two-flop synchronizer
// (Cummings, "Simulation and Synthesis Techniques for Asynchronous FIFO Design").
// Show-ahead read side: r_data is the head entry whenever r_valid is high, r_pop takes it.
// The storage is a plain array read asynchronously, so Vivado builds it from LUTRAM
// (RAM32M/RAM64M): no block RAM, and no read latency to hide.
//
// Each side has its own reset. Hold both while either clock domain is being reset
// (ddr_bridge does): resetting one side alone desynchronizes the pointers.
module async_fifo #(
    parameter int WIDTH = 32,
    parameter int DEPTH = 16          // a power of 2, >= 4
)(
    // write side
    input  logic             w_clk,
    input  logic             w_rst_n,
    input  logic             w_push,
    input  logic [WIDTH-1:0] w_data,
    output logic             w_full,
    // read side
    input  logic             r_clk,
    input  logic             r_rst_n,
    input  logic             r_pop,
    output logic [WIDTH-1:0] r_data,
    output logic             r_valid
);
    localparam int AW = $clog2(DEPTH);

    logic [WIDTH-1:0] mem [DEPTH];
    logic [AW:0] wb, wg, rb, rg;           // binary and Gray pointers, one extra wrap bit
    (* ASYNC_REG = "TRUE" *) logic [AW:0] rg_w1, rg_w2;   // read pointer seen by the writer
    (* ASYNC_REG = "TRUE" *) logic [AW:0] wg_r1, wg_r2;   // write pointer seen by the reader

    function automatic logic [AW:0] bin2gray(logic [AW:0] b);
        return b ^ (b >> 1);
    endfunction

    // ---- write side -------------------------------------------------------------
    logic [AW:0] wb_n;
    assign wb_n   = wb + (AW+1)'(1);
    // full: the Gray pointers differ in exactly their top two bits
    assign w_full = wg == {~rg_w2[AW:AW-1], rg_w2[AW-2:0]};

    always_ff @(posedge w_clk or negedge w_rst_n) begin
        if (!w_rst_n) begin
            wb    <= '0;
            wg    <= '0;
            rg_w1 <= '0;
            rg_w2 <= '0;
        end else begin
            rg_w1 <= rg;
            rg_w2 <= rg_w1;
            if (w_push && !w_full) begin
                wb <= wb_n;
                wg <= bin2gray(wb_n);
            end
        end
    end
    always_ff @(posedge w_clk) begin
        if (w_push && !w_full) mem[wb[AW-1:0]] <= w_data;
    end

    // ---- read side --------------------------------------------------------------
    logic [AW:0] rb_n;
    assign rb_n    = rb + (AW+1)'(1);
    assign r_valid = rg != wg_r2;
    assign r_data  = mem[rb[AW-1:0]];

    always_ff @(posedge r_clk or negedge r_rst_n) begin
        if (!r_rst_n) begin
            rb    <= '0;
            rg    <= '0;
            wg_r1 <= '0;
            wg_r2 <= '0;
        end else begin
            wg_r1 <= wg;
            wg_r2 <= wg_r1;
            if (r_pop && r_valid) begin
                rb <= rb_n;
                rg <= bin2gray(rb_n);
            end
        end
    end

`ifndef SYNTHESIS
    always @(posedge w_clk) if (w_rst_n && w_push && w_full)
        $error("async_fifo: push while full (entry dropped)");
`endif
endmodule
