// Quantizer and zigzag: reads a block's coefficients from jpeg_dct in zigzag order and divides
// each by its quantizer, by multiplying with a stored reciprocal (jpeg_model.quantize):
//   |q| = (|F8| * round(2^16 / Qv) + 2^18) >> 19, the sign of F8, at most 1023
// Out: one coefficient a clock (when the next stage has room) into a FIFO for the Huffman coder.
//
// The reciprocals for a quality Q are built here, in two banks: the quantizer reads one while
// the other is built for the next Q, so a new Q costs no time once its table is ready. The
// builder makes the Q a waiting block needs (a frame's first block with a Q in neither bank),
// else cfg_q (the setting, so the table is ready before the first frame with it). The scale S (5000 / Q below 50, else 200 - 2Q), then for each of the
// 128 entries (luma, chroma) Qv = clamp((base * S + 50) / 100, 1, 255) and round(2^16 / Qv) =
// (2^17 + Qv) / (2 Qv), on one serial divider: ~5,600 clocks (~110 us). A block waits only if
// its Q's table isn't built yet (after reset, or a Q change just before a frame).
// These are the tables an RTP/JPEG receiver rebuilds from the Q in the packet (RFC 2435).
module jpeg_quant #(
    parameter int OUT_DEPTH = 16
)(
    input  logic                clk,
    input  logic                rst_n,
    input  logic [6:0]          cfg_q,       // the quality setting: its table is built ahead
    // jpeg_dct's coefficient buffer
    input  logic                cf_avail,
    input  logic [10:0]         cf_tag,      // {comp[1:0], ffirst, flast, q[6:0]}
    output logic                cf_rd,
    output logic [5:0]          cf_addr,
    input  logic signed [14:0]  cf_data,
    output logic                cf_done,
    // quantized coefficients in zigzag order, to jpeg_huff
    output logic                o_valid,
    input  logic                o_ready,
    output logic signed [10:0]  o_val,
    output logic [5:0]          o_k,         // zigzag index: 0 is DC
    output logic [1:0]          o_comp,
    output logic                o_ffirst,    // with the frame's first block
    output logic                o_flast,     // with the frame's last block
    output logic                building     // the tables are being built
);
    import jpeg_tables_pkg::*;

    // ---- reciprocal table ----------------------------------------------------------------------
    logic [16:0] rc_mem [256];               // {bank, chroma, natural index}
    logic        rc_we;
    logic [7:0]  rc_wa, rc_ra;
    logic [16:0] rc_wd, rc_rd;
    always_ff @(posedge clk) begin
        if (rc_we) rc_mem[rc_wa] <= rc_wd;
        rc_rd <= rc_mem[rc_ra];
    end

    // ---- table builder --------------------------------------------------------------------------
    typedef enum logic [2:0] {T_IDLE, T_S, T_SW, T_V, T_VW, T_R, T_RW} tst_t;
    tst_t        tst;
    logic [6:0]  tbl_q [2];                   // the Q each bank holds
    logic [1:0]  tbl_ok;                      // ...and it is complete
    logic        cur;                         // the bank the quantizer reads
    logic        bb;                          // the bank being built
    logic [6:0]  bq;                          // the Q being built
    logic [6:0]  bi;                          // entry
    logic [12:0] s_scale;
    logic [7:0]  qv;
    logic        dv_start, dv_done;
    logic [19:0] dv_a, dv_q;
    logic [8:0]  dv_b;
    jpeg_div #(.N (20), .D (9)) u_div (
        .clk, .rst_n, .start (dv_start), .a (dv_a), .b (dv_b), .done (dv_done), .q (dv_q)
    );
    logic [6:0] f, fq;                        // Q clamped to 1..99: being built, asked for
    assign f  = (bq == 0) ? 7'd1 : (bq > 7'd99) ? 7'd99 : bq;
    assign fq = (want == 0) ? 7'd1 : (want > 7'd99) ? 7'd99 : want;

    always_comb begin
        dv_start = 1'b0; dv_a = '0; dv_b = '0;
        case (tst)
            T_S: begin dv_start = 1'b1; dv_a = 20'd5000; dv_b = 9'(f); end
            T_V: begin dv_start = 1'b1; dv_a = 20'(QBASE[bi]) * 20'(s_scale) + 20'd50; dv_b = 9'd100; end
            T_R: begin dv_start = 1'b1; dv_a = 20'd131072 + 20'(qv); dv_b = {qv, 1'b0}; end
            default: ;
        endcase
    end
    assign rc_we = tst == T_RW && dv_done;
    assign rc_wa = {bb, bi};
    assign rc_wd = dv_q[16:0];
    assign building = tst != T_IDLE;

    // ---- quantizer ------------------------------------------------------------------------------
    logic        run;                         // issuing a block's 64 reads
    logic [5:0]  qi;
    logic [1:0]  b_comp;
    logic        b_fl;
    logic        need_tbl;
    logic [$clog2(OUT_DEPTH):0] o_count;
    logic        room, issue;
    logic        p1_v, p2_v, p3_v;
    logic        hit_cur, hit_oth, cfg_have, start_bank;
    logic [6:0]  want;
    assign hit_cur  = tbl_ok[cur]  && tbl_q[cur]  == cf_tag[6:0];
    assign hit_oth  = tbl_ok[!cur] && tbl_q[!cur] == cf_tag[6:0];
    // a block can start: a frame's first block needs its Q's table, the others use the current
    assign start_bank = (cf_tag[8] && !hit_cur) ? !cur : cur;
    assign need_tbl = cf_avail && !run && cf_tag[8] && !hit_cur && !hit_oth;
    assign cfg_have = (tbl_ok[cur] && tbl_q[cur] == cfg_q) || (tbl_ok[!cur] && tbl_q[!cur] == cfg_q);
    assign want     = need_tbl ? cf_tag[6:0] : cfg_q;
    assign room  = 32'(o_count) + 32'(p1_v) + 32'(p2_v) + 32'(p3_v) < OUT_DEPTH - 1;
    assign issue = room && (run || (cf_avail && !need_tbl));
    assign cf_rd   = issue;
    assign cf_addr = ZIGZAG[run ? qi : 6'd0];
    assign rc_ra   = {run ? cur : start_bank, run ? (b_comp != 0) : (cf_tag[10:9] != 0), cf_addr};
    assign cf_done = issue && run && qi == 6'd63;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tst <= T_IDLE; tbl_q[0] <= '0; tbl_q[1] <= '0; tbl_ok <= '0; cur <= 1'b0; bb <= 1'b1; bq <= '0; bi <= '0; s_scale <= '0; qv <= '0;
            run <= 1'b0; qi <= '0; b_comp <= '0; b_fl <= 1'b0;
        end else begin
            // table builder
            case (tst)
                // build into the bank the quantizer isn't reading (the block about to switch to it
                // can't, since that bank doesn't hold its Q)
                T_IDLE: if (need_tbl || !cfg_have) begin
                    bq <= want; bb <= (issue && !run) ? !start_bank : !cur; bi <= '0;
                    tbl_ok[(issue && !run) ? !start_bank : !cur] <= 1'b0;
                    tst <= (want < 7'd50) ? T_S : T_V;
                    s_scale <= 13'd200 - 13'({fq, 1'b0});
                end
                T_S:  tst <= T_SW;                           // the divider started: 5000 / Q
                T_SW: if (dv_done) begin s_scale <= dv_q[12:0]; tst <= T_V; end
                T_V:  tst <= T_VW;                           // (base * S + 50) / 100
                T_VW: if (dv_done) begin
                    qv  <= (dv_q == 0) ? 8'd1 : (dv_q > 255) ? 8'd255 : dv_q[7:0];
                    tst <= T_R;
                end
                T_R:  tst <= T_RW;                           // (2^17 + Qv) / (2 Qv)
                T_RW: if (dv_done) begin
                    if (bi == 7'd127) begin
                        tst <= T_IDLE; tbl_ok[bb] <= 1'b1; tbl_q[bb] <= bq;
                    end else begin
                        bi <= bi + 1'b1; tst <= T_V;
                    end
                end
                default: tst <= T_IDLE;
            endcase
            // reads
            if (issue) begin
                if (!run) begin
                    run <= 1'b1; qi <= 6'd1; cur <= start_bank;
                    b_comp <= cf_tag[10:9]; b_fl <= cf_tag[7];
                end else begin
                    qi <= qi + 1'b1;
                    if (qi == 6'd63) run <= 1'b0;
                end
            end
        end
    end

    // pipeline: RAM data (p1) -> product (p2) -> round, clamp (p3) -> FIFO
    logic [5:0]  p1_k, p2_k, p3_k;
    logic [1:0]  p1_c, p2_c, p3_c;
    logic        p1_ff, p2_ff, p3_ff, p1_fl, p2_fl, p3_fl;
    logic        p2_neg;
    logic [30:0] p2_prod;
    logic signed [10:0] p3_val;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p1_v <= 1'b0; p2_v <= 1'b0; p3_v <= 1'b0;
        end else begin
            p1_v <= issue; p2_v <= p1_v; p3_v <= p2_v;
        end
    end
    always_ff @(posedge clk) begin
        logic [13:0] mag;
        logic [11:0] r;
        p1_k  <= run ? qi : 6'd0;
        p1_c  <= run ? b_comp : cf_tag[10:9];
        p1_ff <= run ? 1'b0 : cf_tag[8];
        p1_fl <= run ? (b_fl && qi == 6'd63) : 1'b0;
        mag = cf_data < 0 ? 14'(-cf_data) : 14'(cf_data);
        p2_prod <= 31'(mag) * 31'(rc_rd);
        p2_neg  <= cf_data < 0;
        p2_k <= p1_k; p2_c <= p1_c; p2_ff <= p1_ff; p2_fl <= p1_fl;
        r = 12'((p2_prod + 31'd262144) >> 19);
        if (r > 12'd1023) r = 12'd1023;
        p3_val <= p2_neg ? -$signed({1'b0, r[9:0]}) : $signed({1'b0, r[9:0]});
        p3_k <= p2_k; p3_c <= p2_c; p3_ff <= p2_ff; p3_fl <= p2_fl;
    end

    logic [20:0] o_d;
    /* verilator lint_off UNUSEDSIGNAL */
    logic        o_full;                      // can't fill: reads are issued only with room
    /* verilator lint_on UNUSEDSIGNAL */
    jpeg_fifo #(.W (21), .DEPTH (OUT_DEPTH)) u_out (
        .clk, .rst_n, .wr (p3_v), .din ({p3_val, p3_k, p3_c, p3_ff, p3_fl}), .full (o_full),
        .rd (o_ready), .valid (o_valid), .dout (o_d), .count (o_count)
    );
    assign {o_val, o_k, o_comp, o_ffirst, o_flast} = o_d;
endmodule
