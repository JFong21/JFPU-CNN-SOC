// Shares ddr_bridge's command port between the accelerator's weight cache (wcache, port A) and the
// CPU's caches (rv32i_core's m_* port, port B) - docs/learn/37-caches-and-ddr2.md.
//
// Commands: B first. The CPU stalls on every miss and keeps at most one read in flight, so it
// asks rarely and briefly; the weight cache streams ahead and can wait a cycle.
//
// Read data comes back from the bridge in command order with no backpressure, so a FIFO of
// owner bits (one per read in flight, DEPTH at least the bridge's RSP_DEPTH) says whose each
// answer is.
//
// B resets on its own (b_rst_n: the CPU's reset, which also takes the debugger's ndmreset),
// possibly with one of its reads still in flight. That answer must not be taken for the answer
// to a read the CPU makes after the reset, so reads B had in flight when it reset are counted
// in b_orphans and their answers dropped. Everything else here resets with the bridge's clk
// side (rst_n = link_rst_n), as the weight cache does.
module ddr_arb #(
    parameter int AW    = 23,
    parameter int DEPTH = 64
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          b_rst_n,
    // A: the weight cache
    input  logic          a_valid,
    output logic          a_ready,
    input  logic          a_we,
    input  logic [AW-1:0] a_addr,
    input  logic [127:0]  a_wdata,
    input  logic [15:0]   a_wbe,
    output logic          a_rvalid,
    // B: the CPU's caches
    input  logic          b_valid,
    output logic          b_ready,
    input  logic          b_we,
    input  logic [AW-1:0] b_addr,
    input  logic [127:0]  b_wdata,
    input  logic [15:0]   b_wbe,
    output logic          b_rvalid,
    // the bridge
    output logic          c_valid,
    input  logic          c_ready,
    output logic          c_we,
    output logic [AW-1:0] c_addr,
    output logic [127:0]  c_wdata,
    output logic [15:0]   c_wbe,
    input  logic          r_valid
);
    localparam int PW = $clog2(DEPTH);

    logic pick_b;
    assign pick_b  = b_valid;
    assign c_valid = a_valid || b_valid;
    assign c_we    = pick_b ? b_we    : a_we;
    assign c_addr  = pick_b ? b_addr  : a_addr;
    assign c_wdata = pick_b ? b_wdata : a_wdata;
    assign c_wbe   = pick_b ? b_wbe   : a_wbe;
    assign b_ready = c_ready && pick_b;
    assign a_ready = c_ready && !pick_b;

    // owner of each read in flight, oldest at the head
    logic          own [DEPTH];
    logic [PW-1:0] wp, rp;
    logic          push, own_b;
    assign push  = c_valid && c_ready && !c_we;
    assign own_b = own[rp];
    always_ff @(posedge clk) if (push) own[wp] <= pick_b;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= '0;
            rp <= '0;
        end else begin
            if (push)    wp <= wp + 1'b1;
            if (r_valid) rp <= rp + 1'b1;
        end
    end

    // B's reads in flight, and the ones orphaned by a reset of B
    logic [PW:0] b_out, b_orphans;
    logic        b_rst_q;               // B was in reset last cycle
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b_out     <= '0;
            b_orphans <= '0;
            b_rst_q   <= 1'b0;
        end else begin
            b_rst_q <= !b_rst_n;
            b_out   <= b_out + (PW+1)'(push && pick_b) - (PW+1)'(r_valid && own_b);
            if (!b_rst_n && !b_rst_q)
                b_orphans <= b_out - (PW+1)'(r_valid && own_b);
            else if (r_valid && own_b && b_orphans != '0)
                b_orphans <= b_orphans - 1'b1;
        end
    end

    assign a_rvalid = r_valid && !own_b;
    assign b_rvalid = r_valid &&  own_b && b_orphans == '0 && b_rst_n;

`ifndef SYNTHESIS
    always_ff @(posedge clk)
        if (rst_n && r_valid && wp == rp) $error("ddr_arb: read data with no read in flight");
`endif
endmodule
