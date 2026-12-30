// Keyboard of the wind tunnel: PS/2 bytes (sy_ps2) -> held keys and key presses. A key's make
// code sets its flag (and gives a press pulse if it wasn't held: typematic repeats are not
// presses), the break code (F0 then the code; E0 first for extended keys) clears it. Several keys
// can do the same thing; their flags are ORed. A receive error clears every key.
//   act  0 up   1 down   2 left   3 right    (arrows: move the cursor)
//        4 draw (Space)  5 erase (Delete, Backspace, X)   6/7 brush smaller/larger ([ ])
//        8/9 wind faster/slower (W S)   10/11 tau down/up (A D)   12/13 picture gain -/+ (- =)
//        14 pause (P)  15 one step (N)  16 restart the flow (R)  17 inflow profile (F)
//        18..25 presets 0..7 (number keys)   26 cursor to the middle (C, Home)
module wt_keys (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        byte_v,
    input  logic [7:0]  byte_d,
    input  logic        err,
    output logic [26:0] held,
    output logic [26:0] press             // one-clock pulses
);
    localparam int NK = 32;
    // {extended, code} of each key, and the action it drives
    localparam logic [8:0] CODE [NK] = '{
        9'h175, 9'h172, 9'h16B, 9'h174,                // arrows
        9'h029, 9'h171, 9'h066, 9'h022,                // Space, Delete, Backspace, X
        9'h054, 9'h05B, 9'h01D, 9'h01B, 9'h01C, 9'h023, 9'h04E, 9'h055,
        9'h04D, 9'h031, 9'h02D, 9'h02B,                // P N R F
        9'h045, 9'h016, 9'h01E, 9'h026, 9'h025, 9'h02E, 9'h036, 9'h03D,   // 0..7
        9'h021, 9'h16C,                                // C, Home
        9'h075, 9'h072};                               // keypad 8 / 2 (no E0): up / down too
    localparam int ACT [NK] = '{0, 1, 2, 3, 4, 5, 5, 5, 6, 7, 8, 9, 10, 11, 12, 13,
                                14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 26, 0, 1};
    logic [NK-1:0] k;
    logic          ext, brk;
    logic [26:0]   held_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            k <= '0; ext <= 1'b0; brk <= 1'b0;
        end else if (err) begin
            k <= '0; ext <= 1'b0; brk <= 1'b0;
        end else if (byte_v) begin
            if (byte_d == 8'hE0)      ext <= 1'b1;
            else if (byte_d == 8'hF0) brk <= 1'b1;
            else begin
                for (int i = 0; i < NK; i++)
                    if (CODE[i] == {ext, byte_d}) k[i] <= !brk;
                ext <= 1'b0;
                brk <= 1'b0;
            end
        end
    end
    always_comb begin
        held = '0;
        for (int i = 0; i < NK; i++) if (k[i]) held[ACT[i]] = 1'b1;
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) held_q <= '0; else held_q <= held;
    assign press = held & ~held_q;
endmodule
