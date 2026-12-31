// The text under the map (rd_model.dynamic_text): after each frame and each second, the counters
// of row 26 and the TOPN strongest targets of rows 27..29 into the dynamic text memory that rd_vga
// shows (320 cells: rows 26..29, cell (row - 26) * 80 + column, chesshw font codes, 0 = blank).
//
// Row 26: frames (6 digits, columns 8..13), per second (3, 20..22), targets in the last frame (5,
// 33..37), chirps lost (5, 53..57), CA/GO (65..66), notch (1, 76): right-aligned decimals, leading
// zeros blank, clipped to the digits (a sequential double dabble converts each, 20 clocks).
// A target, 18 characters at row 27 + e / 4, column 1 + 20 (e mod 4): "123M -12.5M/S 18DB"
// (range metres, speed in 0.5 m/s, SNR dB = (snr x 771) >> 16 up to 99); blanks when there is none.
module rd_text import rd_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        go,
    input  logic [31:0] frames,
    input  logic [15:0] fps,
    input  logic [15:0] targets,
    input  logic [31:0] lost,
    input  logic        mode_go,
    input  logic [7:0]  notch,
    input  logic        top_v [TOPN],
    input  det_t        top_t [TOPN],
    output logic        tw_we,
    output logic [8:0]  tw_addr,
    output logic [5:0]  tw_code,
    output logic        busy
);
    localparam logic [5:0] C_A = 6'd11, C_B = 6'd12, C_C = 6'd13, C_D = 6'd14, C_G = 6'd17, C_M = 6'd23,
                           C_O = 6'd25, C_S = 6'd29, C_PLUS = 6'd37, C_MINUS = 6'd38, C_DOT = 6'd39,
                           C_SLASH = 6'd41;
    typedef enum logic [1:0] {S_IDLE, S_CONV, S_EMIT} st_t;
    st_t         st;
    logic        pend;
    logic [4:0]  f;                      // field 0..5, then 6..17 the targets
    logic [4:0]  k;                      // character in the field
    logic [4:0]  step;
    logic [19:0] bin;
    logic [23:0] bcd, bcd_w;
    // snapshot at the start
    logic [19:0] v_num [6];
    logic        s_go;
    logic        s_v [TOPN];
    det_t        s_t [TOPN];

    function automatic logic [19:0] clip(input logic [31:0] v, input logic [19:0] mx);
        return (v > 32'(mx)) ? mx : 20'(v);
    endfunction
    function automatic logic [3:0] div10(input logic [6:0] x);      // x < 100
        return 4'((15'(x) * 15'd205) >> 11);
    endfunction

    // field geometry
    logic [6:0] f_col;
    logic [4:0] f_len;
    logic [1:0] f_row;
    always_comb begin
        f_row = 2'd0;
        case (f)
            5'd0: begin f_col = 7'd8;  f_len = 5'd6; end
            5'd1: begin f_col = 7'd20; f_len = 5'd3; end
            5'd2: begin f_col = 7'd33; f_len = 5'd5; end
            5'd3: begin f_col = 7'd53; f_len = 5'd5; end
            5'd4: begin f_col = 7'd65; f_len = 5'd2; end
            5'd5: begin f_col = 7'd76; f_len = 5'd1; end
            default: begin
                f_row = 2'(((f - 5'd6) >> 2) + 5'd1);
                f_col = 7'd1 + 7'd20 * 7'((f - 5'd6) & 5'd3);
                f_len = 5'd18;
            end
        endcase
    end

    // the character at (f, k)
    logic [5:0] ch;
    always_comb begin
        logic [3:0]  dg;
        logic        lead;
        logic [2:0]  j;
        /* verilator lint_off UNUSEDSIGNAL */
        det_t        t;                  // (its L field is not shown)
        logic        tv;
        logic [7:0]  r, rem;
        logic [1:0]  hd;
        logic [3:0]  rt, ro, st_, so, dt, dn;
        logic [6:0]  a, si, db;
        logic [23:0] dbp;                // (the fraction bits are dropped)
        /* verilator lint_on UNUSEDSIGNAL */
        logic        neg;
        ch = 6'd0;
        j = 3'(f_len - 5'd1 - k);
        dg = bcd[4*j +: 4];
        lead = 1'b1;
        for (int q = 0; q < 6; q++) if (3'(q) > j && bcd[4*q +: 4] != 4'd0) lead = 1'b0;
        t = s_t[f >= 5'd6 ? 4'(f - 5'd6) : 4'd0];
        tv = f >= 5'd6 && s_v[f >= 5'd6 ? 4'(f - 5'd6) : 4'd0];
        r = t.r;
        hd = (r >= 8'd200) ? 2'd2 : (r >= 8'd100) ? 2'd1 : 2'd0;
        rem = r - 8'd100 * 8'(hd);
        rt = div10(rem[6:0]);
        ro = 4'(rem - 8'd10 * 8'(rt));
        neg = t.d < 7'd64;
        a = neg ? 7'd64 - t.d : t.d - 7'd64;
        si = a >> 1;
        st_ = div10(si);
        so = 4'(si - 7'd10 * 7'(st_));
        dbp = 24'(t.snr) * 24'd771;
        db = (dbp[23:16] > 8'd99) ? 7'd99 : 7'(dbp[23:16]);
        dt = div10(db);
        dn = 4'(db - 7'd10 * 7'(dt));
        if (f == 5'd4) ch = (k == 5'd0) ? (s_go ? C_G : C_C) : (s_go ? C_O : C_A);
        else if (f < 5'd6) ch = (dg != 4'd0 || !lead || j == 3'd0) ? 6'(dg) + 6'd1 : 6'd0;
        else if (tv)
            case (k)
                5'd0:  ch = (hd != 2'd0) ? 6'(hd) + 6'd1 : 6'd0;
                5'd1:  ch = (hd != 2'd0 || rt != 4'd0) ? 6'(rt) + 6'd1 : 6'd0;
                5'd2:  ch = 6'(ro) + 6'd1;
                5'd3:  ch = C_M;
                5'd5:  ch = (st_ == 4'd0) ? 6'd0 : (neg ? C_MINUS : C_PLUS);
                5'd6:  ch = (st_ == 4'd0) ? (neg ? C_MINUS : C_PLUS) : 6'(st_) + 6'd1;
                5'd7:  ch = 6'(so) + 6'd1;
                5'd8:  ch = C_DOT;
                5'd9:  ch = a[0] ? 6'd6 : 6'd1;               // "5" or "0"
                5'd10: ch = C_M;
                5'd11: ch = C_SLASH;
                5'd12: ch = C_S;
                5'd14: ch = (dt != 4'd0) ? 6'(dt) + 6'd1 : 6'd0;
                5'd15: ch = 6'(dn) + 6'd1;
                5'd16: ch = C_D;
                5'd17: ch = C_B;
                default: ch = 6'd0;
            endcase
    end

    always_comb begin
        bcd_w = bcd;
        for (int q = 0; q < 6; q++)
            if (bcd_w[4*q +: 4] >= 4'd5) bcd_w[4*q +: 4] = bcd_w[4*q +: 4] + 4'd3;
    end
    wire numeric = f < 5'd6 && f != 5'd4;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; pend <= 1'b0; f <= '0; k <= '0; step <= '0; bin <= '0; bcd <= '0;
            tw_we <= 1'b0; tw_addr <= '0; tw_code <= '0; s_go <= 1'b0;
            for (int q = 0; q < 6; q++) v_num[q] <= '0;
            for (int q = 0; q < TOPN; q++) begin s_v[q] <= 1'b0; s_t[q] <= '0; end
        end else begin
            tw_we <= 1'b0;
            if (go) pend <= 1'b1;
            case (st)
                S_IDLE: if (pend || go) begin
                    pend <= 1'b0;
                    v_num[0] <= clip(frames, 20'd999999);
                    v_num[1] <= clip({16'd0, fps}, 20'd999);
                    v_num[2] <= clip({16'd0, targets}, 20'd99999);
                    v_num[3] <= clip(lost, 20'd99999);
                    v_num[4] <= '0;
                    v_num[5] <= clip({24'd0, notch}, 20'd9);
                    s_go <= mode_go;
                    for (int q = 0; q < TOPN; q++) begin s_v[q] <= top_v[q]; s_t[q] <= top_t[q]; end
                    f <= '0;
                    bin <= clip(frames, 20'd999999); bcd <= '0; step <= '0;
                    st <= S_CONV;
                end
                S_CONV: begin
                    if (!numeric) begin st <= S_EMIT; k <= '0; end
                    else begin
                        bcd <= {bcd_w[22:0], bin[19]};
                        bin <= {bin[18:0], 1'b0};
                        step <= step + 1'b1;
                        if (step == 5'd19) begin st <= S_EMIT; k <= '0; end
                    end
                end
                default: begin                   // S_EMIT
                    tw_we   <= 1'b1;
                    tw_addr <= 9'(f_row) * 9'd80 + 9'(f_col) + 9'(k);
                    tw_code <= ch;
                    if (k == f_len - 5'd1) begin
                        if (f == 5'd17) st <= S_IDLE;
                        else begin
                            f <= f + 1'b1;
                            bin <= (f < 5'd5) ? v_num[3'(f + 1'b1)] : '0;
                            bcd <= '0; step <= '0;
                            st <= S_CONV;
                        end
                    end else k <= k + 1'b1;
                end
            endcase
        end
    end
    assign busy = st != S_IDLE || pend;
endmodule
