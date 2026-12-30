// Keyboard keys for the Sudoku editor, from PS/2 scan code set 2 bytes (sy_ps2 output).
// Presses only (a release, F0 xx, is skipped); a held key repeats (the keyboard resends it).
//   arrows move the cursor      1-9 (top row or keypad) put a digit   0, Space, Backspace, Delete clear
//   Enter solve                  Esc stop                              Tab next built-in puzzle
//   F1 clear the whole grid
module sat_keys (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       byte_v,
    input  logic [7:0] byte_d,
    input  logic       err,
    output logic       key_v,
    output logic [4:0] key             // 0..9 digit (0 = clear), then the codes below
);
    localparam logic [4:0] K_UP = 5'd10, K_DOWN = 5'd11, K_LEFT = 5'd12, K_RIGHT = 5'd13,
                           K_ENTER = 5'd14, K_ESC = 5'd15, K_TAB = 5'd16, K_CLRALL = 5'd17;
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
                            9'h016, 9'h069: key <= 5'd1;
                            9'h01E, 9'h072: key <= 5'd2;
                            9'h026, 9'h07A: key <= 5'd3;
                            9'h025, 9'h06B: key <= 5'd4;
                            9'h02E, 9'h073: key <= 5'd5;
                            9'h036, 9'h074: key <= 5'd6;
                            9'h03D, 9'h06C: key <= 5'd7;
                            9'h03E, 9'h075: key <= 5'd8;
                            9'h046, 9'h07D: key <= 5'd9;
                            9'h045, 9'h070, 9'h029, 9'h066, 9'h171: key <= 5'd0;  // 0, kp0, Space, BkSp, Del
                            9'h175: key <= K_UP;
                            9'h172: key <= K_DOWN;
                            9'h16B: key <= K_LEFT;
                            9'h174: key <= K_RIGHT;
                            9'h05A, 9'h15A: key <= K_ENTER;
                            9'h076: key <= K_ESC;
                            9'h00D: key <= K_TAB;
                            9'h005: key <= K_CLRALL;
                            default: key_v <= 1'b0;
                        endcase
                    end
                end
            end
        end
    end
endmodule
