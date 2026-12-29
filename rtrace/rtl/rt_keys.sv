// Held keys from the PS/2 byte stream (sy_ps2): a key's make code sets its flag, the break
// code (F0 then the code; E0 first for the extended keys) clears it. Several keys may do the
// same thing (W or Up arrow); their flags are ORed into the action bits rt_scene reads.
//   fwd: W, Up     back: S, Down     left/right (sideways): A / D
//   turn left/right: Q / E, Left / Right    look up/down: PgUp / PgDn
//   rise/sink: R / F                        Home: camera back to the start
// A receive error clears every key (a lost break code must not leave the camera moving).
module rt_keys (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        byte_v,
    input  logic [7:0]  byte_d,
    input  logic        err,
    output logic [10:0] act                // fwd back left right yl yr pu pd up down home
);
    localparam int NK = 15;
    // {extended, code} of each key, and the action bit it drives
    localparam logic [8:0] CODE [NK] = '{9'h01D, 9'h175, 9'h01B, 9'h172, 9'h01C, 9'h023, 9'h015, 9'h16B,
                                          9'h024, 9'h174, 9'h17D, 9'h17A, 9'h02D, 9'h02B, 9'h16C};
    localparam int ACT [NK] = '{0, 0, 1, 1, 2, 3, 4, 4, 5, 5, 6, 7, 8, 9, 10};
    logic [NK-1:0] held;
    logic          ext, brk;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            held <= '0; ext <= 1'b0; brk <= 1'b0;
        end else if (err) begin
            held <= '0; ext <= 1'b0; brk <= 1'b0;
        end else if (byte_v) begin
            if (byte_d == 8'hE0)      ext <= 1'b1;
            else if (byte_d == 8'hF0) brk <= 1'b1;
            else begin
                for (int i = 0; i < NK; i++)
                    if (CODE[i] == {ext, byte_d}) held[i] <= !brk;
                ext <= 1'b0;
                brk <= 1'b0;
            end
        end
    end
    always_comb begin
        act = '0;
        for (int i = 0; i < NK; i++) if (held[i]) act[ACT[i]] = 1'b1;
    end
endmodule
