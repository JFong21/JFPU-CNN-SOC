// Keyboard keys for the chess board, from PS/2 scan code set 2 bytes (sy_ps2 output).
// Key presses only: a release (F0 xx) is skipped; a held key repeats (the keyboard resends it).
//
//   arrows  move the cursor          Enter / Space  pick up / put down (promote to a queen)
//   Esc     drop the picked piece (in PC link mode: play on from the keyboard)
//   Backspace  take back a move
//   Q R B N promote to that piece (instead of Enter)
//   F1 new game   F2 swap sides   F3 engine moves now (takes over the side to move)
//   F4 turn the board around
module ch_keys (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       byte_v,
    input  logic [7:0] byte_d,
    input  logic       err,
    output logic       key_v,
    output logic [3:0] key
);
    localparam logic [3:0] K_UP = 4'd1, K_DOWN = 4'd2, K_LEFT = 4'd3, K_RIGHT = 4'd4, K_ENTER = 4'd5,
                           K_ESC = 4'd6, K_BACK = 4'd7, K_Q = 4'd8, K_R = 4'd9, K_B = 4'd10, K_N = 4'd11,
                           K_NEW = 4'd12, K_SWAP = 4'd13, K_GO = 4'd14, K_FLIP = 4'd15;
    logic brk, ext;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            brk <= 1'b0; ext <= 1'b0; key_v <= 1'b0; key <= '0;
        end else begin
            key_v <= 1'b0;
            if (err) begin
                brk <= 1'b0; ext <= 1'b0;
            end else if (byte_v) begin
                if (byte_d == 8'hF0) brk <= 1'b1;
                else if (byte_d == 8'hE0) ext <= 1'b1;
                else begin
                    brk <= 1'b0;
                    ext <= 1'b0;
                    if (!brk) begin
                        key_v <= 1'b1;
                        case ({ext, byte_d})
                            9'h175: key <= K_UP;
                            9'h172: key <= K_DOWN;
                            9'h16B: key <= K_LEFT;
                            9'h174: key <= K_RIGHT;
                            9'h05A, 9'h15A, 9'h029: key <= K_ENTER;   // Enter, keypad Enter, Space
                            9'h076: key <= K_ESC;
                            9'h066: key <= K_BACK;
                            9'h015: key <= K_Q;
                            9'h02D: key <= K_R;
                            9'h032: key <= K_B;
                            9'h031: key <= K_N;
                            9'h005: key <= K_NEW;
                            9'h006: key <= K_SWAP;
                            9'h004: key <= K_GO;
                            9'h00C: key <= K_FLIP;
                            default: key_v <= 1'b0;
                        endcase
                    end
                end
            end
        end
    end
endmodule
