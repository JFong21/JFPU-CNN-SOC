// Proof tokens -> binary DRAT bytes (the format drat-trim reads with -f binary):
//   'a' -> 0x61, 'd' -> 0x64, end -> 0x00, literal (2 var + sign, the solver's own code) -> varint:
//   7 bits per byte, low bits first, bit 7 set when another byte follows.
module sat_drat #(parameter int LW = 13) (
    input  logic          clk,
    input  logic          rst_n,
    input  logic          clr,                // drop a pending second byte (abandoned proof)
    input  logic          t_v,
    input  logic [LW+1:0] t_tok,          // {kind, literal}: kind 0 literal, 1 'a', 2 'd', 3 end
    output logic          t_rdy,
    output logic          b_v,
    output logic [7:0]    b_d,
    input  logic          b_rdy
);
    logic          hi;                    // second byte of a literal pending
    logic [13:0]   lit;
    wire  [1:0]    kind = t_tok[LW+1:LW];
    wire  [13:0]   tl   = 14'(t_tok[LW-1:0]);
    wire           big  = tl >= 14'd128;

    always_comb begin
        b_v = 0; b_d = '0; t_rdy = 0;
        if (hi) begin
            b_v = 1; b_d = 8'(lit >> 7);
        end else if (t_v) begin
            b_v = 1;
            unique case (kind)
                2'd0: b_d = {big, tl[6:0]};
                2'd1: b_d = 8'h61;
                2'd2: b_d = 8'h64;
                default: b_d = 8'h00;
            endcase
            t_rdy = b_rdy;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hi <= 0; lit <= '0;
        end else if (clr) hi <= 0;
        else if (b_rdy) begin
            if (hi) hi <= 0;
            else if (t_v && kind == 2'd0 && big) begin hi <= 1; lit <= tl; end
        end
    end

    initial assert (LW <= 14) else $error("sat_drat: literals over 14 bits need a third byte");
endmodule
