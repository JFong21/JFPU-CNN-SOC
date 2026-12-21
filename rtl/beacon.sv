// Strobe light and siren for the search drone: tells a person on the ground they've been
// seen, and marks the spot for the team walking in.
//
//   strobe  the anti-collision light's double flash: on 0..FLASH_MS, off, on again from
//           2 * FLASH_MS for FLASH_MS, then dark until the second is up
//   siren   a square wave for a loudspeaker amplifier, the European "hi-lo": HI_HZ for
//           HALF_MS, LO_HZ for HALF_MS, repeat
// Each runs while its enable is high and starts its pattern from the top when enabled.
module beacon #(
    parameter int CLK_HZ   = 100_000_000,
    parameter int FLASH_MS = 50,
    parameter int HALF_MS  = 500,
    parameter int HI_HZ    = 960,
    parameter int LO_HZ    = 770
)(
    input  logic clk,
    input  logic rst_n,
    input  logic strobe_en,
    input  logic siren_en,
    output logic strobe,
    output logic siren
);
    localparam int MS     = CLK_HZ / 1000;
    localparam int HI_DIV = CLK_HZ / (2 * HI_HZ);
    localparam int LO_DIV = CLK_HZ / (2 * LO_HZ);
    localparam int CW     = $clog2((MS > LO_DIV ? MS : LO_DIV) + 1);

    // one millisecond tick, shared
    logic [CW-1:0] ms_cnt;
    logic          tick;
    assign tick = ms_cnt == CW'(MS - 1);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) ms_cnt <= '0;
        else        ms_cnt <= tick ? '0 : ms_cnt + 1'b1;
    end

    // strobe: position in the second
    logic [9:0] st_ms;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_ms <= '0; strobe <= 1'b0;
        end else begin
            if (!strobe_en) st_ms <= '0;
            else if (tick) st_ms <= st_ms == 10'd999 ? '0 : st_ms + 1'b1;
            strobe <= strobe_en && (st_ms < 10'(FLASH_MS) ||
                                    (st_ms >= 10'(2 * FLASH_MS) && st_ms < 10'(3 * FLASH_MS)));
        end
    end

    // siren: which tone, and the square wave
    logic [9:0]    sr_ms;
    logic          lo_tone;
    logic [CW-1:0] half;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sr_ms <= '0; lo_tone <= 1'b0; half <= '0; siren <= 1'b0;
        end else if (!siren_en) begin
            sr_ms <= '0; lo_tone <= 1'b0; half <= '0; siren <= 1'b0;
        end else begin
            if (tick) begin
                if (sr_ms == 10'(HALF_MS - 1)) begin
                    sr_ms   <= '0;
                    lo_tone <= !lo_tone;
                end else sr_ms <= sr_ms + 1'b1;
            end
            if (half >= CW'((lo_tone ? LO_DIV : HI_DIV) - 1)) begin
                half  <= '0;
                siren <= !siren;
            end else half <= half + 1'b1;
        end
    end
endmodule
