// The backprojector (ct_model.bp_pair and disp): one pass over the 256 x 256 image a pair of views,
// 16 pixels a clock (a row in 16 groups of 16; lane j does pixel x = 16 g + j), 4096 clocks a pass.
// Each lane has its own copy of the two filtered views (ct_ram_half, written by ct_filt), so it can
// read where its pixel's ray lands; the accumulator and the display are one wide word an address.
//
// Per lane and view: t = t00 + x cs - y sn (Q.20; a row adds 16 cs a group, a row down subtracts
// sn), i = t >> 20, f = t[19:12], v = q[i] + ((q[i+1] - q[i]) f + 128) >> 8 (0 outside 0..255).
// The pixel: acc = (first pair ? 0 : acc) + v_a + v_b, saturated to 27 bits; on the screen
// pix = clamp(((sat25(acc) g + 2^19) >> 20) + O, 0, 255), g = min((G << 8) / k, 2^23 - 1) for the k views
// so far, dithered to 4 bits.
//
// Pipeline (all lanes together):
//   p0  t of the lane's pixel for both views (registered)
//   p1  the lane buffers' read addresses {bank, i}; f and "inside" kept
//   p2  {q[i], q[i+1]} for both views: the difference
//   p3  the products
//   p4  v_a + v_b; the accumulator read is issued
//   p5  the new accumulator
//   p6  written back; times g
//   p7  grey, dithered
//   p8  the display word written
// A display pass (after a new window, or when asked) runs the same pipeline adding nothing and
// writing only the display. While ct_udp reads the image back (rb_req) no pass starts; rb_gnt says
// the read port is its own (ra rb_addr, data rb_data two clocks later).
module ct_bp import ct_pkg::*; (
    input  logic          clk,
    input  logic          rst_n,
    input  logic [31:0]   now,
    input  logic [15:0]   G,             // the display settings in force
    input  logic signed [15:0] O,
    input  logic          redisp,        // (a pulse) the settings changed: draw the display again
    // the lanes' buffers' write port (ct_filt)
    input  logic [1:0]    lw_we,
    input  logic [8:0]    lw_wa,
    input  logic [17:0]   lw_wd_a,
    input  logic [17:0]   lw_wd_b,
    input  logic [1:0]    lfull,
    input  pair_t         lmeta [2],
    output logic          lfree_v,
    output logic          lfree_b,
    // the display's read port (VGA)
    input  logic [11:0]   dv_ra,         // {y, group}
    output logic [63:0]   dv_rd,
    // reading the image back
    input  logic          rb_req,
    output logic          rb_gnt,
    input  logic [15:0]   rb_addr,       // {y, x}
    output logic signed [WA-1:0] rb_data,
    // a scan done
    output logic          done_v,
    output logic [15:0]   done_scan,
    output logic [15:0]   done_k,
    output logic [31:0]   done_cyc,
    output logic [31:0]   done_ip,
    output logic [15:0]   done_port,
    output logic [11:0]   k,
    output logic          pass_done,
    output logic [31:0]   n_pairs,
    output logic [31:0]   n_scans,
    output logic          busy
);
`include "ct_tables.svh"
    typedef enum logic [2:0] {S_IDLE, S_SETUP, S_DIV, S_PASS, S_DRAIN} st_t;
    st_t         st;
    logic        bb, dsp_only;
    /* verilator lint_off UNUSEDSIGNAL */
    pair_t       lm;                   // (filt was used by ct_filt)
    /* verilator lint_on UNUSEDSIGNAL */
    logic [11:0] knew;
    logic [15:0] g_G;
    logic signed [15:0] g_O;
    logic        pend;
    assign busy   = st != S_IDLE;
    assign rb_gnt = st == S_IDLE && rb_req;

    // ---- the display gain: min((G << 8) / knew, 2^23 - 1) (ct_div, 24 clocks) ------------------------
    logic        dv_go, dv_done;
    logic [22:0] gq;
    logic [4:0]  ds;
    ct_div u_div (.clk, .rst_n, .go (dv_go), .num (g_G), .den (knew), .done (dv_done), .q (gq));

    // ---- geometry -----------------------------------------------------------------------------------
    logic signed [31:0] trow_a, trow_b, tg_a, tg_b, c16a, c16b;
    logic signed [31:0] offa [LANES];
    logic signed [31:0] offb [LANES];
    logic [7:0]  y;
    logic [3:0]  gx;
    function automatic logic signed [31:0] t00(input logic signed [31:0] cs, input logic signed [31:0] sn);
        logic signed [41:0] d;
        d = 42'sd255 * (42'(sn) - 42'(cs)) + (42'sd255 <<< 20);
        return 32'(d >>> 1);
    endfunction
    function automatic logic signed [31:0] jmul(input logic [3:0] j, input logic signed [31:0] cs);
        return (j[0] ? cs : 32'sd0) + (j[1] ? cs <<< 1 : 32'sd0) + (j[2] ? cs <<< 2 : 32'sd0) +
               (j[3] ? cs <<< 3 : 32'sd0);
    endfunction

    // ---- control ---------------------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; bb <= 1'b0; dsp_only <= 1'b0; lm <= '0; knew <= '0; k <= '0; g_G <= '0; g_O <= '0;
            pend <= 1'b1; ds <= '0; dv_go <= 1'b0; lfree_v <= 1'b0; lfree_b <= 1'b0;
            trow_a <= '0; trow_b <= '0; tg_a <= '0; tg_b <= '0; c16a <= '0; c16b <= '0; y <= '0; gx <= '0;
            for (int j = 0; j < LANES; j++) begin offa[j] <= '0; offb[j] <= '0; end
            done_v <= 1'b0; done_scan <= '0; done_k <= '0; done_cyc <= '0; done_ip <= '0; done_port <= '0;
            pass_done <= 1'b0; n_pairs <= '0; n_scans <= '0;
        end else begin
            lfree_v <= 1'b0; done_v <= 1'b0; pass_done <= 1'b0; dv_go <= 1'b0;
            if (redisp) pend <= 1'b1;
            case (st)
                S_IDLE: if (!rb_req) begin
                    if (lfull[bb]) begin
                        automatic pair_t m = lmeta[bb];
                        automatic logic [12:0] kk = m.first ? 13'(m.two ? 2 : 1) : 13'(k) + 13'(m.two ? 2 : 1);
                        lm <= m; dsp_only <= 1'b0;
                        knew <= (kk > 13'(MAXK)) ? 12'(MAXK) : kk[11:0];
                        g_G <= G; g_O <= O; pend <= redisp;
                        st <= S_SETUP;
                    end else if (pend) begin
                        lm <= '0; dsp_only <= 1'b1; knew <= k;
                        g_G <= G; g_O <= O; pend <= redisp;
                        st <= S_SETUP;
                    end
                end
                S_SETUP: begin
                    trow_a <= t00(lm.csa, lm.sna); tg_a <= t00(lm.csa, lm.sna);
                    trow_b <= t00(lm.csb, lm.snb); tg_b <= t00(lm.csb, lm.snb);
                    c16a <= lm.csa <<< 4; c16b <= lm.csb <<< 4;
                    for (int j = 0; j < LANES; j++) begin
                        offa[j] <= jmul(4'(j), lm.csa);
                        offb[j] <= jmul(4'(j), lm.csb);
                    end
                    dv_go <= 1'b1;
                    y <= '0; gx <= '0;
                    st <= S_DIV;
                end
                S_DIV: if (dv_done && !dv_go) st <= S_PASS;
                S_PASS: begin
                    gx <= gx + 1'b1;
                    if (gx == 4'd15) begin
                        trow_a <= trow_a - lm.sna; tg_a <= trow_a - lm.sna;
                        trow_b <= trow_b - lm.snb; tg_b <= trow_b - lm.snb;
                        y <= y + 1'b1;
                        if (y == 8'd255) st <= S_DRAIN;
                    end else begin
                        tg_a <= tg_a + c16a; tg_b <= tg_b + c16b;
                    end
                    ds <= '0;
                end
                default: begin                   // S_DRAIN: the last group through the pipeline
                    ds <= ds + 1'b1;
                    if (ds == 5'd10) begin
                        st <= S_IDLE;
                        k <= knew;
                        pass_done <= 1'b1;
                        if (!dsp_only) begin
                            lfree_v <= 1'b1; lfree_b <= bb; bb <= !bb;
                            n_pairs <= n_pairs + 1'b1;
                            if (lm.last) begin
                                done_v <= 1'b1; done_scan <= lm.scan; done_k <= 16'(knew);
                                done_cyc <= now - lm.t0; done_ip <= lm.ip; done_port <= lm.port;
                                n_scans <= n_scans + 1'b1;
                            end
                        end
                    end
                end
            endcase
        end
    end

    // ---- the pipeline ----------------------------------------------------------------------------------
    // p0 -> p1: the lanes' t
    logic signed [31:0] t1a [LANES];
    logic signed [31:0] t1b [LANES];
    logic        v1, v2, v3, v4, v5, v6, v7, v8;
    logic [11:0] a1, a2, a3, a4, a5, a6, a7, a8;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; v4 <= 1'b0; v5 <= 1'b0; v6 <= 1'b0; v7 <= 1'b0; v8 <= 1'b0; end
        else begin v1 <= st == S_PASS; v2 <= v1; v3 <= v2; v4 <= v3; v5 <= v4; v6 <= v5; v7 <= v6; v8 <= v7; end
    end
    always_ff @(posedge clk) begin
        a1 <= {y, gx}; a2 <= a1; a3 <= a2; a4 <= a3; a5 <= a4; a6 <= a5; a7 <= a6; a8 <= a7;
        for (int j = 0; j < LANES; j++) begin
            t1a[j] <= tg_a + offa[j];
            t1b[j] <= tg_b + offb[j];
        end
    end

    // the accumulator: 4096 x (16 x 27), the display 4096 x (16 x 4)
    logic [LANES*WA-1:0] acc_rd, acc_wd;
    logic [11:0]         acc_ra;
    logic                acc_we;
    logic [11:0]         acc_wa;
    assign acc_ra = (st == S_IDLE) ? rb_addr[15:4] : a4;
    ct_ram_sdp #(.AW (12), .DW (LANES * WA)) u_acc (
        .clk, .we (acc_we), .wa (acc_wa), .wd (acc_wd), .ra (acc_ra), .rd (acc_rd)
    );
    logic [3:0] rb_x1;
    always_ff @(posedge clk) begin
        rb_x1   <= rb_addr[3:0];
        rb_data <= acc_rd[WA*rb_x1 +: WA];
    end
    logic        dsp_we;
    logic [63:0] dsp_wd;
    ct_ram_sdp #(.AW (12), .DW (64), .INIT (1'b1)) u_dsp (
        .clk, .we (dsp_we), .wa (a8), .wd (dsp_wd), .ra (dv_ra), .rd (dv_rd)
    );

    localparam logic signed [WA-1:0] AMAX = WA'((1 << (WA - 1)) - 1);
    localparam logic signed [24:0]   M25 = 25'sd16777215;
    for (genvar j = 0; j < LANES; j++) begin : g_lane
        // p1: addresses
        logic [35:0] qa_rd, qb_rd;
        logic [8:0]  ra_a, ra_b;
        logic        in1a, in1b, in2a, in2b, in3a, in3b;
        logic [7:0]  f1a, f1b, f2a, f2b;
        assign ra_a = {bb, t1a[j][27:20]};
        assign ra_b = {bb, t1b[j][27:20]};
        ct_ram_half #(.AW (9)) u_qa (.clk, .we (lw_we), .wa (lw_wa), .wd (lw_wd_a), .ra (ra_a), .rd (qa_rd));
        ct_ram_half #(.AW (9)) u_qb (.clk, .we (lw_we), .wa (lw_wa), .wd (lw_wd_b), .ra (ra_b), .rd (qb_rd));
        always_ff @(posedge clk) begin
            in1a <= t1a[j][31:28] == 4'd0 && !dsp_only;
            in1b <= t1b[j][31:28] == 4'd0 && !dsp_only && lm.two;
            f1a <= t1a[j][19:12];
            f1b <= t1b[j][19:12];
        end
        // p2: the differences
        logic signed [17:0] q0a, q0b;
        logic signed [18:0] dfa, dfb;
        always_ff @(posedge clk) begin
            q0a <= $signed(qa_rd[35:18]); dfa <= $signed(qa_rd[17:0]) - $signed(qa_rd[35:18]);
            q0b <= $signed(qb_rd[35:18]); dfb <= $signed(qb_rd[17:0]) - $signed(qb_rd[35:18]);
            in2a <= in1a; in2b <= in1b; f2a <= f1a; f2b <= f1b;
        end
        // p3: the products
        logic signed [17:0] q3a, q3b;
        logic signed [27:0] pra, prb;
        always_ff @(posedge clk) begin
            q3a <= q0a; q3b <= q0b; in3a <= in2a; in3b <= in2b;
            pra <= dfa * $signed({1'b0, f2a});
            prb <= dfb * $signed({1'b0, f2b});
        end
        // p4: the sum
        logic signed [20:0] v4s;
        always_ff @(posedge clk) begin
            automatic logic signed [19:0] va = in3a ? 20'(q3a) + 20'((pra + 28'sd128) >>> 8) : 20'sd0;
            automatic logic signed [19:0] vb = in3b ? 20'(q3b) + 20'((prb + 28'sd128) >>> 8) : 20'sd0;
            v4s <= 21'(va) + 21'(vb);
        end
        // p5: the accumulator
        logic signed [WA-1:0] acc5;
        always_ff @(posedge clk) begin
            automatic logic signed [WA:0] s = (lm.first && !dsp_only) ? (WA+1)'(v4s)
                                              : (WA+1)'($signed(acc_rd[WA*j +: WA])) + (WA+1)'(v4s);
            acc5 <= (s > (WA+1)'(AMAX)) ? AMAX : (s < -(WA+1)'(AMAX) - 1) ? -AMAX - 1 : WA'(s);
        end
        assign acc_wd[WA*j +: WA] = acc5;
        // p6: times g
        logic signed [48:0] m6;
        always_ff @(posedge clk) begin
            automatic logic signed [24:0] a25 = (acc5 > 27'(M25)) ? M25 : (acc5 < -27'(M25) - 1) ? -M25 - 1 : 25'(acc5);
            m6 <= a25 * $signed({1'b0, gq});
        end
        // p7: grey, dithered
        logic [3:0] d7;
        always_ff @(posedge clk) begin
            automatic logic signed [29:0] pv = 30'((m6 + 49'sd524288) >>> PSH) + 30'(g_O);   // (|acc g| < 2^47)
            automatic logic [7:0] g8 = (pv < 0) ? 8'd0 : (pv > 30'sd255) ? 8'd255 : 8'(pv);
            automatic logic [4:0] g5 = 5'((9'(g8) + 9'(ct_bayer(a7[5:4], 2'(j)))) >> 4);
            d7 <= (g5 > 5'd15) ? 4'd15 : g5[3:0];
        end
        assign dsp_wd[4*j +: 4] = d7;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin acc_we <= 1'b0; acc_wa <= '0; end
        else begin
            acc_we <= v5 && !dsp_only;        // (p5's value is written at p6)
            acc_wa <= a5;
        end
    end
    assign dsp_we = v8;
endmodule
