// ct_div (ct/rtl/ct_div.sv, guide 85): the CT display gain divider, for any run of go pulses with
// free num and den (k-induction, so for every length of run):
//   - done is low for 24 clocks after a go with den != 0 and high from the 25th until the next go;
//     for den = 0 it is high at once and q = 0
//   - it keeps step with a textbook long division run alongside in the harness, which keeps its
//     remainder 25 bits wide and its quotient whole: the design's 12-bit remainder, 13-bit compare
//     and shared dividend/quotient register lose nothing, and once done q = min(Q, 2^23 - 1) for
//     the reference's quotient Q = (num << 8) / den
// (a check by multiplication, num << 8 = Q * den + r, chokes the solvers: hours a step)
module ct_div_formal (
    input logic        clk,
    input logic        go,
    input logic [15:0] num_in,
    input logic [11:0] den_in
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;
    logic        started = 1'b0;
    logic [11:0] den = '0;
    logic [5:0]  n = '0;                 // clocks since that go, stops at 63
    logic        done;
    logic [22:0] q;
    ct_div dut (.clk, .rst_n, .go (go && rst_n), .num (num_in), .den (den_in), .done, .q);
    always_ff @(posedge clk)
        if (rst_n && go) begin started <= 1'b1; den <= den_in; n <= '0; end
        else if (started && n != 6'd63) n <= n + 1'b1;

    // the reference: on go, remainder 0 and the dividend to come; each clock one bit moves down
    logic [24:0] rr = '0;
    logic [23:0] rn = '0, rq = '0;       // dividend bits still to come (top first), quotient so far
    wire  [24:0] r2 = {rr[23:0], rn[23]};
    always_ff @(posedge clk)
        if (rst_n && go) begin rr <= '0; rn <= {num_in, 8'd0}; rq <= '0; end
        else if (started && den != '0 && n < 6'd24) begin
            rn <= rn << 1;
            if (r2 >= 25'(den)) begin rr <= r2 - 25'(den); rq <= {rq[22:0], 1'b1}; end
            else begin rr <= r2; rq <= {rq[22:0], 1'b0}; end
        end
    wire  [4:0]  s  = dut.ds;
    wire  [23:0] qm = (24'd1 << s) - 24'd1;
    always_comb if (rst_n) begin
        if (!started) begin
            assert (!done && !dut.busy);
        end else if (den == '0) begin
            assert (done && !dut.busy && q == '0);
        end else begin
            assert (dut.dd == den);
            assert (done == (n >= 6'd24));
            assert (dut.busy == !done);
            assert (rr < 25'(den) && 25'(dut.dr) == rr);
            if (!done) begin
                assert (5'(n) == s && s <= 5'd23);
                assert ((dut.dq & qm) == (rq & qm) && (rq & ~qm) == '0);
                assert ((dut.dq & ~qm) == rn);
            end else begin
                assert (s == 5'd24 && dut.dq == rq);
                assert (q == ((rq > 24'd8388607) ? 23'h7fffff : rq[22:0]));
            end
        end
    end
`ifdef COVER
    always_comb cover (rst_n && started && done && den != '0 && q == 23'h7fffff);
    always_comb cover (rst_n && started && done && den == 12'd4095 && q != '0);
`endif
endmodule
