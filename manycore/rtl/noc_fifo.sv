// First-word-fall-through FIFO in block RAM (the network interface's receive buffer).
// The storage is a simple dual-port RAM with a registered read (one RAMB18 for 512 x 33);
// the word at the head sits in an output register, dout, valid whenever the FIFO isn't empty.
// cnt counts both. full / empty come straight from flops.
module noc_fifo #(
    parameter int WIDTH = 33,
    parameter int DEPTH = 512            // storage words, a power of 2 (the output register is one more)
)(
    input  logic             clk,
    input  logic             rst_n,
    input  logic             push,
    input  logic [WIDTH-1:0] din,
    output logic             full,
    input  logic             pop,        // ignored when empty
    output logic [WIDTH-1:0] dout,
    output logic             empty,
    output logic [$clog2(DEPTH+1):0] cnt
);
    localparam int AW = $clog2(DEPTH);
    logic [WIDTH-1:0] mem [DEPTH];
    logic [AW-1:0]    wp, rp;
    logic [AW:0]      n;                 // words in mem
    logic             ov;                // dout holds a word
    logic             rd, do_pop, do_push;

    assign full    = n == (AW+1)'(DEPTH);
    assign empty   = !ov;
    assign do_push = push && !full;
    assign do_pop  = pop && ov;
    assign rd      = n != '0 && (!ov || do_pop);
    assign cnt     = ($clog2(DEPTH+1)+1)'(n) + ($clog2(DEPTH+1)+1)'(ov);

    always_ff @(posedge clk) begin
        if (do_push) mem[wp] <= din;
        if (rd)      dout    <= mem[rp];
    end

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            wp <= '0; rp <= '0; n <= '0; ov <= 1'b0;
        end else begin
            if (do_push) wp <= wp + 1'b1;
            if (rd)      rp <= rp + 1'b1;
            n  <= n + (AW+1)'(do_push) - (AW+1)'(rd);
            ov <= rd || (ov && !do_pop);
        end
endmodule
