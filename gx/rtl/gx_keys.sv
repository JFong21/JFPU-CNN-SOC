// The keyboard: PS/2 bytes (synth/rtl/sy_ps2.sv) -> held keys and key presses. A key's make code
// sets its flag, its break code (F0, then the code; E0 first for the extended keys) clears it.
// A press (`hit`) is a make code of a key that wasn't held, so the keyboard's repeats don't count.
// A receive error lets go of every key (a lost break code must not leave the view turning).
//   held: 0 yaw left (Left)    1 yaw right (Right)  2 pitch up (Up)   3 pitch down (Down)
//         4 pan left (A)       5 pan right (D)      6 pan up (W)      7 pan down (S)
//         8 zoom in (Q, PgUp, =, keypad +)          9 zoom out (E, PgDn, -, keypad -)
//   hit:  0 run/pause (Space)  1 view home (Home)   2 trails (T)
//         3 slower: dt / 2 ([) 4 faster: dt x 2 (]) 5 fewer steps a frame (,)  6 more (.)
module gx_keys (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       byte_v,
    input  logic [7:0] byte_d,
    input  logic       err,
    output logic [9:0] held,
    output logic [6:0] hit                 // one-clock pulses
);
    localparam int NK = 23;
    localparam logic [8:0] CODE [NK] = '{
        9'h16B, 9'h174, 9'h175, 9'h172, 9'h01C, 9'h023, 9'h01D, 9'h01B,
        9'h015, 9'h17D, 9'h055, 9'h079, 9'h024, 9'h17A, 9'h04E, 9'h07B,
        9'h029, 9'h16C, 9'h02C, 9'h054, 9'h05B, 9'h041, 9'h049};
    // what each key does: 0..9 held bits, 10..16 hit bits
    localparam int ACT [NK] = '{0, 1, 2, 3, 4, 5, 6, 7, 8, 8, 8, 8, 9, 9, 9, 9, 10, 11, 12, 13, 14, 15, 16};
    logic [NK-1:0] down;
    logic          ext, brk;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            down <= '0; ext <= 1'b0; brk <= 1'b0; hit <= '0;
        end else begin
            hit <= '0;
            if (err) begin
                down <= '0; ext <= 1'b0; brk <= 1'b0;
            end else if (byte_v) begin
                if (byte_d == 8'hE0)      ext <= 1'b1;
                else if (byte_d == 8'hF0) brk <= 1'b1;
                else begin
                    for (int i = 0; i < NK; i++)
                        if (CODE[i] == {ext, byte_d}) begin
                            down[i] <= !brk;
                            if (!brk && !down[i] && ACT[i] >= 10) hit[ACT[i] - 10] <= 1'b1;
                        end
                    ext <= 1'b0;
                    brk <= 1'b0;
                end
            end
        end
    end
    always_comb begin
        held = '0;
        for (int i = 0; i < NK; i++) if (down[i] && ACT[i] < 10) held[ACT[i]] = 1'b1;
    end
endmodule
