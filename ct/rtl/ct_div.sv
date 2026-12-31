// The display gain for k views: q = min((num << 8) / den, 2^23 - 1), 0 when den = 0 (ct_model.gain).
// Restoring division, a quotient bit a clock: go starts it, done rises 25 clocks after go (and
// at once for den = 0) until the next go; q holds the answer meanwhile.
module ct_div (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        go,
    input  logic [15:0] num,
    input  logic [11:0] den,
    output logic        done,
    output logic [22:0] q
);
    logic [23:0] dq;                     // the dividend's bits still to come, then the quotient's
    logic [11:0] dr;                     // the remainder (below den)
    logic [11:0] dd;
    logic [4:0]  ds;
    logic        busy;
    wire  [12:0] r2 = {dr, dq[23]};
    wire         ge = r2 >= {1'b0, dd};
    wire  [23:0] qf = {dq[22:0], ge};
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dq <= '0; dr <= '0; dd <= '0; ds <= '0; busy <= 1'b0; done <= 1'b0; q <= '0;
        end else if (go) begin
            dq <= {num, 8'd0}; dr <= '0; dd <= den; ds <= '0;
            busy <= den != '0; done <= den == '0;
            if (den == '0) q <= '0;
        end else if (busy) begin
            dr <= 12'(ge ? r2 - {1'b0, dd} : r2);
            dq <= qf;
            ds <= ds + 1'b1;
            if (ds == 5'd23) begin
                busy <= 1'b0; done <= 1'b1;
                q <= (qf > 24'd8388607) ? 23'd8388607 : qf[22:0];
            end
        end
    end
endmodule
