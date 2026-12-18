// LEDs and the 8-digit 7-segment display.
//
// LED15 (left) .. LED0 (right) light up under the direction the sound comes from, assuming the
// array lies along the board with mic 0 on the left. Right four digits: that angle, e.g. " -45°",
// or "----" when it's quiet. Left four digits: "P" and log2 of the loudest beam's power, which
// is the number to compare with the quiet threshold on SW4..0.
module bf_display #(
    parameter int REFRESH_LOG2 = 18           // 2**18 / 100 MHz = 2.6 ms for all 8 digits
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic [5:0]  beam,                 // beam to show, 0..36
    input  logic        quiet,
    input  logic        manual,
    input  logic [31:0] pow,
    output logic [15:0] led,
    output logic [7:0]  seg_n,                // {DP, G, F, E, D, C, B, A}, active low
    output logic [7:0]  an_n
);
    localparam logic [6:0] S_BLANK = 7'h00, S_DASH = 7'h40, S_P = 7'h73, S_DEG = 7'h63;

    function automatic logic [6:0] digit(input logic [3:0] d);
        case (d)
            4'd0: return 7'h3F; 4'd1: return 7'h06; 4'd2: return 7'h5B; 4'd3: return 7'h4F;
            4'd4: return 7'h66; 4'd5: return 7'h6D; 4'd6: return 7'h7D; 4'd7: return 7'h07;
            4'd8: return 7'h7F; 4'd9: return 7'h6F; default: return S_BLANK;
        endcase
    endfunction

    // angle = -90 + 5 * beam
    logic [6:0] mag;
    logic       neg;
    logic [3:0] tens, ones, ptens, pones;
    logic [4:0] lg;
    always_comb begin
        neg  = beam < 6'd18;
        mag  = neg ? 7'(90 - 5 * int'(beam)) : 7'(5 * int'(beam) - 90);
        tens = 4'(int'(mag) / 10);
        ones = 4'(int'(mag) % 10);
        lg   = '0;
        for (int i = 0; i < 32; i++) if (pow[i]) lg = 5'(i);
        ptens = 4'(int'(lg) / 10);
        pones = 4'(int'(lg) % 10);
    end

    logic [6:0] pat [8];
    always_comb begin
        pat[7] = S_P;
        pat[6] = manual ? S_DASH : S_BLANK;     // "P-" marks manual steering
        pat[5] = digit(ptens);
        pat[4] = digit(pones);
        if (quiet && !manual) begin
            pat[3] = S_DASH; pat[2] = S_DASH; pat[1] = S_DASH; pat[0] = S_DASH;
        end else begin
            pat[3] = neg ? S_DASH : S_BLANK;
            pat[2] = tens == 0 ? S_BLANK : digit(tens);
            pat[1] = digit(ones);
            pat[0] = S_DEG;
        end
    end

    logic [REFRESH_LOG2-1:0] cnt;
    logic [2:0]              dig;
    assign dig = cnt[REFRESH_LOG2-1 -: 3];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt <= '0; seg_n <= '1; an_n <= '1; led <= '0;
        end else begin
            logic [3:0] pos;
            cnt   <= cnt + 1'b1;
            seg_n <= {1'b1, ~pat[dig]};
            an_n  <= ~(8'b1 << dig);
            pos   = 4'((int'(beam) * 15 + 18) / 36);   // 0..15, beam 0 (-90) -> 0
            led   <= (quiet && !manual) ? 16'h0 : 16'h8000 >> pos;
        end
    end
endmodule
