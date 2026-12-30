// Small synchronous FIFO (registers / LUT RAM), first-word-fall-through: dout is valid while
// cnt != 0. push is ignored when full, pop when empty. clr empties it (and wins over both).
module sat_fifo #(
    parameter int W = 8,
    parameter int D = 16
)(
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic                 clr,
    input  logic                 push,
    input  logic [W-1:0]         din,
    input  logic                 pop,
    output logic [W-1:0]         dout,
    output logic [$clog2(D):0]   cnt
);
    localparam int A = $clog2(D);
    logic [W-1:0] m [D];
    logic [A-1:0] wp, rp;
    wire do_push = push && cnt != D[A:0] && !clr;
    wire do_pop  = pop && cnt != '0;
    assign dout = m[rp];
    always_ff @(posedge clk) if (do_push) m[wp] <= din;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= '0; rp <= '0; cnt <= '0;
        end else if (clr) begin
            wp <= '0; rp <= '0; cnt <= '0;
        end else begin
            if (do_push) wp <= wp + 1'b1;
            if (do_pop) rp <= rp + 1'b1;
            cnt <= cnt + (do_push ? 1'b1 : 1'b0) - (do_pop ? 1'b1 : 1'b0);
        end
    end
endmodule
