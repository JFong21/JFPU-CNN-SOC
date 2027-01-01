// USB keyboard keys (PS/2 set 2 scan codes from synth/rtl/sy_ps2) -> what the player does.
//   left / right arrow (or A / D)   held: move the paddle yourself (you take over the game)
//   H           hand the game back to the network
//   R           learn again from a new seed      T  learn again from the same seed
//   0 .. 5      training speed: paused, 1, 8, 64, 512 decisions a frame, as fast as it goes
//   Space       pause / run training             V  show the training game instead of the demo
// A byte error (err) forgets a half-read E0 / F0 prefix.
module rl_keys (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       byte_v,
    input  logic [7:0] byte_d,
    input  logic       err,
    output logic       left,               // held
    output logic       right,              // held
    output logic       k_hand,             // pulses
    output logic       k_new,
    output logic       k_same,
    output logic       k_pause,
    output logic       k_view,
    output logic       k_speed,
    output logic [2:0] speed
);
    logic ext, brk;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ext <= 1'b0; brk <= 1'b0; left <= 1'b0; right <= 1'b0;
            k_hand <= 1'b0; k_new <= 1'b0; k_same <= 1'b0; k_pause <= 1'b0; k_view <= 1'b0;
            k_speed <= 1'b0; speed <= 3'd0;
        end else begin
            k_hand <= 1'b0; k_new <= 1'b0; k_same <= 1'b0; k_pause <= 1'b0; k_view <= 1'b0; k_speed <= 1'b0;
            if (err) begin
                ext <= 1'b0; brk <= 1'b0;
            end else if (byte_v) begin
                if (byte_d == 8'hE0)      ext <= 1'b1;
                else if (byte_d == 8'hF0) brk <= 1'b1;
                else begin
                    ext <= 1'b0; brk <= 1'b0;
                    case ({ext, byte_d})
                        {1'b1, 8'h6B}, {1'b0, 8'h1C}: left  <= !brk;   // left arrow, A
                        {1'b1, 8'h74}, {1'b0, 8'h23}: right <= !brk;   // right arrow, D
                        default: if (!brk && !ext) case (byte_d)
                            8'h33: k_hand  <= 1'b1;                    // H
                            8'h2D: k_new   <= 1'b1;                    // R
                            8'h2C: k_same  <= 1'b1;                    // T
                            8'h29: k_pause <= 1'b1;                    // Space
                            8'h2A: k_view  <= 1'b1;                    // V
                            8'h45: begin k_speed <= 1'b1; speed <= 3'd0; end
                            8'h16: begin k_speed <= 1'b1; speed <= 3'd1; end
                            8'h1E: begin k_speed <= 1'b1; speed <= 3'd2; end
                            8'h26: begin k_speed <= 1'b1; speed <= 3'd3; end
                            8'h25: begin k_speed <= 1'b1; speed <= 3'd4; end
                            8'h2E: begin k_speed <= 1'b1; speed <= 3'd5; end
                            default: ;
                        endcase
                    endcase
                end
            end
        end
    end
endmodule
