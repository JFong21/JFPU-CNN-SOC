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

    // Everything here is a small lookup: angle digits and LED position per beam are worked
    // out at elaboration (the loop index is a constant), so no dividers end up in hardware.
    // Inputs are registered first; they change at most every 42 ms.
    typedef struct packed {
        logic       neg;
        logic [3:0] tens, ones, led;
    } binfo_t;

    function automatic binfo_t beam_info(input logic [5:0] b);
        binfo_t r;
        r = '0;
        for (int i = 0; i < 64; i++) begin
            int a, k;
            k = i > 36 ? 36 : i;
            a = -90 + 5 * k;
            if (b == 6'(i)) begin
                r.neg  = a < 0;
                r.tens = 4'((a < 0 ? -a : a) / 10);
                r.ones = 4'((a < 0 ? -a : a) % 10);
                r.led  = 4'((k * 15 + 18) / 36);       // 0..15, beam 0 (-90) -> 0
            end
        end
        return r;
    endfunction

    function automatic logic [7:0] two_digits(input logic [4:0] v);   // 0..31 -> {tens, ones}
        logic [7:0] r;
        r = '0;
        for (int i = 0; i < 32; i++) if (v == 5'(i)) r = {4'(i / 10), 4'(i % 10)};
        return r;
    endfunction

    logic [5:0] beam_q;
    logic       quiet_q, manual_q;
    logic [4:0] lg_q;
    binfo_t     bi;
    logic [7:0] lgd;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            beam_q <= '0; quiet_q <= 1'b1; manual_q <= 1'b0; lg_q <= '0;
        end else begin
            logic [4:0] lg;
            lg = '0;
            for (int i = 0; i < 32; i++) if (pow[i]) lg = 5'(i);
            beam_q   <= beam;
            quiet_q  <= quiet;
            manual_q <= manual;
            lg_q     <= lg;
        end
    end
    assign bi  = beam_info(beam_q);
    assign lgd = two_digits(lg_q);

    logic [6:0] pat [8];
    always_comb begin
        pat[7] = S_P;
        pat[6] = manual_q ? S_DASH : S_BLANK;   // "P-" marks manual steering
        pat[5] = digit(lgd[7:4]);
        pat[4] = digit(lgd[3:0]);
        if (quiet_q && !manual_q) begin
            pat[3] = S_DASH; pat[2] = S_DASH; pat[1] = S_DASH; pat[0] = S_DASH;
        end else begin
            // the minus sign sits next to the first digit: "-45o", " -5o"
            pat[3] = bi.neg && bi.tens != 0 ? S_DASH : S_BLANK;
            pat[2] = bi.tens != 0 ? digit(bi.tens) : bi.neg ? S_DASH : S_BLANK;
            pat[1] = digit(bi.ones);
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
            cnt   <= cnt + 1'b1;
            seg_n <= {1'b1, ~pat[dig]};
            an_n  <= ~(8'b1 << dig);
            led   <= (quiet_q && !manual_q) ? 16'h0 : 16'h8000 >> bi.led;
        end
    end
endmodule
