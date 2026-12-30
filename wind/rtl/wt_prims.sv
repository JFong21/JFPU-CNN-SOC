// Small building blocks of the wind tunnel solver. Everything in the solver moves with one
// clock enable (ce): when the solver is held, every register and RAM port stands still, so the
// stream of cells picks up exactly where it stopped.

// Simple dual-port RAM: one write port, one read port with two registers (RAM + output
// register, as a block RAM's DOB_REG), so read data arrives 2 enabled clocks after its address.
module wt_ram #(
    parameter int WD    = 16,
    parameter int DEPTH = 1024,
    parameter int AW    = $clog2(DEPTH)
)(
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [WD-1:0] wd,
    input  logic          re,             // read enable (moves both read registers)
    input  logic [AW-1:0] raddr,
    output logic [WD-1:0] rd
);
    logic [WD-1:0] mem [DEPTH];
    logic [WD-1:0] q1;
`ifndef SYNTHESIS
    initial for (int i = 0; i < DEPTH; i++) mem[i] = '0;
`endif
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wd;
        if (re) begin
            q1 <= mem[raddr];
            rd <= q1;
        end
    end
endmodule

// Delay line: dout = din of K enabled clocks ago (K >= 3), as a circular buffer in RAM: written at
// wp, read at wp + 1 (the oldest entry), then two read registers: K = (K - 1) + 2 - 1 + 1.
module wt_delay #(
    parameter int WD = 16,
    parameter int K  = 16
)(
    input  logic          clk,
    input  logic          ce,
    input  logic [WD-1:0] din,
    output logic [WD-1:0] dout
);
    localparam int D  = K - 1;
    localparam int AW = (D > 1) ? $clog2(D) : 1;
    logic [AW-1:0] wp, rp;
    always_ff @(posedge clk) if (ce) wp <= (wp == AW'(D - 1)) ? '0 : wp + 1'b1;
    assign rp = (wp == AW'(D - 1)) ? '0 : wp + 1'b1;
`ifndef SYNTHESIS
    initial wp = '0;
`endif
    wt_ram #(.WD (WD), .DEPTH (D)) u_ram (.clk, .we (ce), .waddr (wp), .wd (din), .re (ce), .raddr (rp), .rd (dout));
endmodule

// Where one stage of the solver is: the cell it holds, OFF enabled clocks behind the read address.
// After reset the stage holds cell N - OFF of step -1 (a step that never happened: live = 0) and
// moves one cell per enabled clock; par is the step's parity (which bank of settings it uses).
module wt_pos #(
    parameter int W   = 256,
    parameter int H   = 64,
    parameter int OFF = 0
)(
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic                 ce,
    output logic [$clog2(W)-1:0] x,
    output logic [$clog2(H)-1:0] y,
    output logic                 par,
    output logic                 live,
    output logic                 last          // x == W-1 and y == H-1
);
    localparam int N  = W * H;
    localparam int P0 = (OFF == 0) ? 0 : N - (OFF % N);
    initial assert (OFF < N) else $fatal(1, "wt_pos: offset beyond one step");
    assign last = (x == $bits(x)'(W - 1)) && (y == $bits(y)'(H - 1));
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x <= $bits(x)'(P0 % W); y <= $bits(y)'(P0 / W);
            par <= (OFF != 0); live <= (OFF == 0);
        end else if (ce) begin
            if (x == $bits(x)'(W - 1)) begin
                x <= '0;
                if (y == $bits(y)'(H - 1)) begin
                    y <= '0; par <= !par; live <= 1'b1;
                end else y <= y + 1'b1;
            end else x <= x + 1'b1;
        end
    end
endmodule

// Integer square root, 16 bits -> 8: the input registered, then one root bit per stage, digit
// by digit (latency 9).
module wt_isqrt #(parameter int TW = 1) (
    input  logic          clk,
    input  logic          ce,
    input  logic [15:0]   a,
    input  logic [TW-1:0] ti,             // carried beside the root
    output logic [7:0]    r,
    output logic [TW-1:0] to
);
    logic [15:0]   num [9];
    logic [15:0]   res [9];
    logic [TW-1:0] tag [9];
    always_ff @(posedge clk) if (ce) begin
        num[0] <= a;
        res[0] <= '0;
        tag[0] <= ti;
        for (int k = 0; k < 8; k++) begin
            if (num[k] >= res[k] + (16'(1) << (14 - 2 * k))) begin
                num[k+1] <= num[k] - (res[k] + (16'(1) << (14 - 2 * k)));
                res[k+1] <= (res[k] >> 1) + (16'(1) << (14 - 2 * k));
            end else begin
                num[k+1] <= num[k];
                res[k+1] <= res[k] >> 1;
            end
            tag[k+1] <= tag[k];
        end
    end
    assign r  = res[8][7:0];
    assign to = tag[8];
endmodule

// a WD-bit value, N enabled clocks later (N = 0: a wire); no reset, so Vivado can use SRLs
module wt_dly #(
    parameter int WD = 1,
    parameter int N  = 1
)(
    input  logic          clk,
    input  logic          ce,
    input  logic [WD-1:0] d,
    output logic [WD-1:0] q
);
    generate
        if (N == 0) begin : g0
            assign q = d;
        end else begin : gn
            (* srl_style = "reg_srl_reg" *) logic [WD-1:0] sr [N];
            always_ff @(posedge clk) if (ce) begin
                sr[0] <= d;
                for (int i = 1; i < N; i++) sr[i] <= sr[i-1];
            end
            assign q = sr[N-1];
        end
    endgenerate
endmodule
