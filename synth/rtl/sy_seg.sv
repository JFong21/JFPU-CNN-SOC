// 7-segment display: the last note played, the keyboard's octave, voices sounding, clipping.
//
//   digit 7  note letter (A b C d E F G), decimal point = sharp
//   digit 6  its octave (MIDI: C4 = middle C = note 60)
//   digit 4  the keyboard's octave setting (left/right arrows), "o" in front on digit 5
//   digit 3  "C" for 0.3 s after the mix clipped
//   digits 1..0  voices sounding, 0..16
// Each digit is lit for 2**(REF-3) clocks in turn (REF = 17: 1.3 ms, the whole display at 95 Hz).
// Segments and anodes are active low (the board's common-anode displays).
module sy_seg #(
    parameter int REF = 17
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        note_v,
    input  logic [6:0]  note,
    input  logic [2:0]  octave,
    input  logic [4:0]  nvoices,
    input  logic        clip,
    output logic [6:0]  seg,               // {CG, CF, CE, CD, CC, CB, CA}
    output logic        dp,
    output logic [7:0]  an
);
    // 7-bit patterns, bit 0 = segment a ... bit 6 = g (1 = lit)
    function automatic logic [6:0] hex7(input logic [3:0] v);
        case (v)
            4'd0: return 7'h3F; 4'd1: return 7'h06; 4'd2: return 7'h5B; 4'd3: return 7'h4F;
            4'd4: return 7'h66; 4'd5: return 7'h6D; 4'd6: return 7'h7D; 4'd7: return 7'h07;
            4'd8: return 7'h7F; 4'd9: return 7'h6F;
            default: return 7'h00;
        endcase
    endfunction
    // semitone -> letter pattern and sharp
    function automatic logic [7:0] name7(input logic [3:0] s);
        case (s)
            4'd0:  return {1'b0, 7'h39};   // C
            4'd1:  return {1'b1, 7'h39};   // C#
            4'd2:  return {1'b0, 7'h5E};   // d
            4'd3:  return {1'b1, 7'h5E};   // d#
            4'd4:  return {1'b0, 7'h79};   // E
            4'd5:  return {1'b0, 7'h71};   // F
            4'd6:  return {1'b1, 7'h71};   // F#
            4'd7:  return {1'b0, 7'h3D};   // G
            4'd8:  return {1'b1, 7'h3D};   // G#
            4'd9:  return {1'b0, 7'h77};   // A
            4'd10: return {1'b1, 7'h77};   // A#
            default: return {1'b0, 7'h7C}; // b
        endcase
    endfunction

    // note -> {octave, semitone}, a 128-entry table (a divider by 12 would be ~12 logic levels)
    function automatic logic [7:0] div12(input int n);
        return {4'(n < 12 ? 0 : n / 12 - 1), 4'(n % 12)};
    endfunction
    localparam logic [7:0] DIV12 [128] = '{
        div12(0), div12(1), div12(2), div12(3), div12(4), div12(5), div12(6), div12(7),
        div12(8), div12(9), div12(10), div12(11), div12(12), div12(13), div12(14), div12(15),
        div12(16), div12(17), div12(18), div12(19), div12(20), div12(21), div12(22), div12(23),
        div12(24), div12(25), div12(26), div12(27), div12(28), div12(29), div12(30), div12(31),
        div12(32), div12(33), div12(34), div12(35), div12(36), div12(37), div12(38), div12(39),
        div12(40), div12(41), div12(42), div12(43), div12(44), div12(45), div12(46), div12(47),
        div12(48), div12(49), div12(50), div12(51), div12(52), div12(53), div12(54), div12(55),
        div12(56), div12(57), div12(58), div12(59), div12(60), div12(61), div12(62), div12(63),
        div12(64), div12(65), div12(66), div12(67), div12(68), div12(69), div12(70), div12(71),
        div12(72), div12(73), div12(74), div12(75), div12(76), div12(77), div12(78), div12(79),
        div12(80), div12(81), div12(82), div12(83), div12(84), div12(85), div12(86), div12(87),
        div12(88), div12(89), div12(90), div12(91), div12(92), div12(93), div12(94), div12(95),
        div12(96), div12(97), div12(98), div12(99), div12(100), div12(101), div12(102), div12(103),
        div12(104), div12(105), div12(106), div12(107), div12(108), div12(109), div12(110), div12(111),
        div12(112), div12(113), div12(114), div12(115), div12(116), div12(117), div12(118), div12(119),
        div12(120), div12(121), div12(122), div12(123), div12(124), div12(125), div12(126), div12(127)};
    logic [3:0] semi, oct;                 // note = 12 (oct + 1) + semi, oct as 0..9 (C-1 shown as 0)
    logic       have;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            semi <= '0; oct <= '0; have <= 1'b0;
        end else if (note_v) begin
            have <= 1'b1;
            {oct, semi} <= DIV12[note];
        end
    end

    logic [REF-1:0] cnt;
    logic [24:0]    clip_t;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt <= '0; clip_t <= '0;
        end else begin
            cnt <= cnt + 1'b1;
            if (clip) clip_t <= 25'd30_000_000;
            else if (clip_t != 0) clip_t <= clip_t - 25'd1;
        end
    end

    wire [2:0] dig = cnt[REF-1 -: 3];
    logic [7:0] pat;                       // {dp, g..a}
    always_comb begin
        pat = '0;
        case (dig)
            3'd7: pat = have ? name7(semi) : 8'h40;
            3'd6: pat = have ? {1'b0, hex7(oct)} : 8'h40;
            3'd5: pat = {1'b0, 7'h5C};                         // o
            3'd4: pat = {1'b0, hex7(4'(octave))};
            3'd3: pat = clip_t != 0 ? {1'b0, 7'h39} : 8'h00;
            3'd1: pat = nvoices >= 5'd10 ? {1'b0, hex7(4'd1)} : 8'h00;
            3'd0: pat = {1'b0, hex7(nvoices >= 5'd10 ? 4'(nvoices - 5'd10) : 4'(nvoices))};
            default: pat = '0;
        endcase
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            seg <= '1; dp <= 1'b1; an <= '1;
        end else begin
            seg <= ~pat[6:0];
            dp  <= ~pat[7];
            an  <= ~(8'd1 << dig);
        end
    end
endmodule
