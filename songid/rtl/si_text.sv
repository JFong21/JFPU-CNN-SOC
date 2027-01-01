// The screen's changing text (si_model.dynamic_text), written into si_vga's text memory:
//   row 0  source "MIC"/"ETH", frames so far in the clip, songs in the library     after each frame
//   row 1  "MATCH   "/"NO MATCH", the title, mm:ss into the song, votes c1 and c2   after each clip
//   row 29 the clip's frames, peaks, pairs, hits and votes                           after each clip
// Numbers right-aligned, clipped to their digits, leading zeros blank (mm and ss keep theirs); a
// sequential double dabble converts each (20 clocks). Text memory address: row slot (0, 1, 2 for
// row 29) x 80 + column; data {class[1:0], font code[5:0]}.
module si_text import si_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        ev_live,       // row 0 is out of date
    input  logic        ev_res,        // rows 1 and 29 are
    input  logic        mic,
    input  logic [12:0] frame,
    input  logic [5:0]  nsongs,
    input  res_t        res,
    output logic [8:0]  ti_addr,       // the title memory's read port (song x 16 + i): data a clock later
    input  logic [5:0]  ti_q,
    output logic        tw_we,
    output logic [7:0]  tw_addr,
    output logic [7:0]  tw_data,
    output logic        busy
);
    localparam logic [5:0] C_SP = 6'd0, C_A = 6'd11, C_C = 6'd13, C_E = 6'd15, C_H = 6'd18, C_I = 6'd19,
                           C_M = 6'd23, C_N = 6'd24, C_O = 6'd25, C_T = 6'd30;
    localparam int NF = 14;                // fields: 0..2 row 0, 3..8 row 1, 9..13 row 29
    typedef enum logic [2:0] {X_IDLE, X_FIELD, X_CONV, X_EMIT, X_TITLE} st_t;
    st_t         st;
    logic        p_live, p_res;
    logic [3:0]  f, f_end;
    logic [4:0]  k, step;
    logic [19:0] bin;
    logic [23:0] bcd;
    // snapshot of the values
    logic        s_mic, s_match;
    logic [19:0] v [NF];
    logic [4:0]  s_song;

    function automatic logic [19:0] clip(input logic [31:0] x, input logic [19:0] mx);
        return (x > 32'(mx)) ? mx : 20'(x);
    endfunction
    // field geometry: slot, column, length, kind (0 number, 1 zero-padded number, 2 text, 3 title)
    logic [1:0] fs, fk;
    logic [6:0] fc;
    logic [4:0] fl;
    always_comb begin
        fs = 2'd0; fc = 7'd0; fl = 5'd0; fk = 2'd0;
        case (f)
            4'd0:  begin fs = 2'd0; fc = 7'd31; fl = 5'd3;  fk = 2'd2; end
            4'd1:  begin fs = 2'd0; fc = 7'd44; fl = 5'd5;  end
            4'd2:  begin fs = 2'd0; fc = 7'd58; fl = 5'd2;  end
            4'd3:  begin fs = 2'd1; fc = 7'd1;  fl = 5'd8;  fk = 2'd2; end
            4'd4:  begin fs = 2'd1; fc = 7'd10; fl = 5'd16; fk = 2'd3; end
            4'd5:  begin fs = 2'd1; fc = 7'd31; fl = 5'd2;  fk = 2'd1; end
            4'd6:  begin fs = 2'd1; fc = 7'd34; fl = 5'd2;  fk = 2'd1; end
            4'd7:  begin fs = 2'd1; fc = 7'd44; fl = 5'd3;  end
            4'd8:  begin fs = 2'd1; fc = 7'd51; fl = 5'd3;  end
            4'd9:  begin fs = 2'd2; fc = 7'd8;  fl = 5'd5;  end
            4'd10: begin fs = 2'd2; fc = 7'd21; fl = 5'd5;  end
            4'd11: begin fs = 2'd2; fc = 7'd34; fl = 5'd5;  end
            4'd12: begin fs = 2'd2; fc = 7'd46; fl = 5'd6;  end
            default: begin fs = 2'd2; fc = 7'd60; fl = 5'd6; end
        endcase
    end
    // the fixed-text fields' characters
    function automatic logic [5:0] txt(input logic [3:0] fld, input logic [4:0] i, input logic m, input logic mt);
        logic [5:0] c;
        c = C_SP;
        if (fld == 4'd0) begin
            case (i)
                5'd0: c = m ? C_M : C_E;
                5'd1: c = m ? C_I : C_T;
                default: c = m ? C_C : C_H;
            endcase
        end else begin                     // status: "MATCH   " / "NO MATCH"
            case (i)
                5'd0: c = mt ? C_M : C_N;
                5'd1: c = mt ? C_A : C_O;
                5'd2: c = mt ? C_T : C_SP;
                5'd3: c = mt ? C_C : C_M;
                5'd4: c = mt ? C_H : C_A;
                5'd5: c = mt ? C_SP : C_T;
                5'd6: c = mt ? C_SP : C_C;
                5'd7: c = mt ? C_SP : C_H;
                default: c = C_SP;
            endcase
        end
        return c;
    endfunction

    // the digit of a field (k from the left) and whether it is a leading zero still
    logic [3:0] dig;
    logic       lead;
    wire [4:0] pos = fl - 5'd1 - k;
    assign dig = bcd[4 * pos[2:0] +: 4];
    wire [1:0] cls = (f == 4'd3 && s_match) ? 2'd3 : 2'd2;
    wire blank_field = (f >= 4'd4 && f <= 4'd6) && !s_match;   // title, mm, ss: blank without a match

    assign busy = st != X_IDLE || p_live || p_res;
    assign ti_addr = {s_song, k[3:0]};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= X_IDLE; p_live <= 1'b0; p_res <= 1'b0; f <= '0; f_end <= '0; k <= '0; step <= '0; bin <= '0;
            bcd <= '0; lead <= 1'b0; s_mic <= 1'b0; s_match <= 1'b0; s_song <= '0;
            for (int i = 0; i < NF; i++) v[i] <= '0;
            tw_we <= 1'b0; tw_addr <= '0; tw_data <= '0;
        end else begin
            tw_we <= 1'b0;
            if (ev_live) p_live <= 1'b1;
            if (ev_res)  p_res <= 1'b1;
            case (st)
                X_IDLE: begin
                    if (p_res && !ev_res) begin
                        p_res <= 1'b0;
                        s_match <= res.match; s_song <= res.s1;
                        v[5] <= 20'(res.secs / 9'd60); v[6] <= 20'(res.secs % 9'd60);
                        v[7] <= 20'(res.c1); v[8] <= 20'(res.c2);
                        v[9] <= clip(32'(res.frames), 20'd99999); v[10] <= clip(32'(res.peaks), 20'd99999);
                        v[11] <= clip(32'(res.pairs), 20'd99999); v[12] <= clip(res.hits, 20'd999999);
                        v[13] <= clip(res.votes, 20'd999999);
                        f <= 4'd3; f_end <= 4'd13; st <= X_FIELD;
                    end else if (p_live && !ev_live) begin
                        p_live <= 1'b0;
                        s_mic <= mic; v[1] <= clip(32'(frame), 20'd99999); v[2] <= 20'(nsongs);
                        f <= 4'd0; f_end <= 4'd2; st <= X_FIELD;
                    end
                end
                X_FIELD: begin
                    k <= '0; lead <= 1'b1;
                    if (fk == 2'd2 || blank_field) st <= X_EMIT;
                    else if (fk == 2'd3) st <= X_TITLE;
                    else begin bin <= v[f]; bcd <= '0; step <= '0; st <= X_CONV; end
                end
                X_CONV: begin                    // double dabble: add 3 to digits >= 5, then shift
                    automatic logic [23:0] b = bcd;
                    for (int d = 0; d < 6; d++) if (b[4 * d +: 4] >= 4'd5) b[4 * d +: 4] = b[4 * d +: 4] + 4'd3;
                    bcd <= {b[22:0], bin[19]};
                    bin <= {bin[18:0], 1'b0};
                    step <= step + 1'b1;
                    if (step == 5'd19) st <= X_EMIT;
                end
                X_TITLE: begin                   // address k is out: the code comes a clock later
                    st <= X_EMIT;
                end
                X_EMIT: begin
                    automatic logic [5:0] code;
                    automatic logic       last = k == fl - 5'd1;
                    if (blank_field)      code = C_SP;
                    else if (fk == 2'd2)  code = txt(f, k, s_mic, s_match);
                    else if (fk == 2'd3)  code = ti_q;
                    else if (fk == 2'd0 && lead && dig == 4'd0 && !last) code = C_SP;
                    else                  code = 6'(dig) + 6'd1;          // font: '0' is code 1
                    if (dig != 4'd0) lead <= 1'b0;
                    tw_we <= 1'b1; tw_addr <= 8'(fs * 7'd80) + 8'(fc) + 8'(k); tw_data <= {cls, code};
                    if (fk == 2'd2 || fk == 2'd3) begin
                        if (fk == 2'd3 && !blank_field) st <= X_TITLE;
                    end
                    if (last) begin
                        if (f == f_end) st <= X_IDLE;
                        else begin f <= f + 1'b1; st <= X_FIELD; end
                    end
                    k <= k + 1'b1;
                end
                default: st <= X_IDLE;
            endcase
        end
    end
endmodule
