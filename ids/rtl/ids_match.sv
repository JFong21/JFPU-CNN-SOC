// The matcher: every rule as one long bit-parallel NFA ("shift-and", ids_rules.py), one payload
// byte per clock, and the reporter that turns match bits into alerts.
//
//   byte -> B[c] (NPOS bits from NPOS/64 block RAMs, one read) -> one step of the state D:
//     E  = (((D << 1) | I | first*IA) & B[c]) | (D & R & B[c])
//     Df = E | F ;  X = Df - L, in 64-bit segments ;  D' = E | (A & (~X ^ Df))
//   hits = D' & M & ~done  (done: match bits already reported in this packet)
//
// Hits stop the byte pipeline while a priority encoder hands them out one per clock (lowest
// position first) to the reporter: posmap (position -> rule slot) -> rule table (id, proto,
// port) -> filter and once-per-packet check -> alert. The rule image is double banked: writes
// (from ids_ctl) go to the shadow bank, commit swaps the banks and copies the new masks into
// the flip-flops the step uses (5 x NPOS/64 clocks) and derives F and L from A.
module ids_match #(
    parameter int NPOS = 1024            // positions, a power of two >= 128
)(
    input  logic                clk,
    input  logic                rst_n,
    // rule image writes into the shadow bank
    input  logic                wr_v,
    input  logic [31:0]         wr_a,
    input  logic [7:0]          wr_d,
    input  logic                commit,         // pulse, while idle
    output logic                commit_busy,
    // packet control (the parser), while idle
    input  logic                pkt_start,      // a new packet: forget what it reported
    input  ids_pkg::pkt_t       pkt,            // held through the packet
    input  logic                d_clear,
    input  logic                ld_v,
    input  logic [$clog2(NPOS/64)-1:0] ld_w,
    input  logic [63:0]         ld_d,
    input  logic [$clog2(NPOS/64)-1:0] st_w,
    output logic [63:0]         st_d,
    // payload bytes
    input  logic                b_v,
    input  logic [7:0]          b_d,
    input  logic                b_first,        // the stream's offset 0 (^ rules may start)
    input  logic [31:0]         b_off,
    output logic                b_room,         // room for a byte the clock after next
    output logic                idle,
    // alerts
    output logic                a_v,
    output ids_pkg::alert_t     a_d
);
    import ids_pkg::*;
    localparam int NW  = NPOS / 64;
    localparam int WB  = $clog2(NW);
    localparam int NB  = NPOS / 8;                  // bytes per row / mask
    localparam int NBL = $clog2(NB);
    localparam int PB  = $clog2(NPOS);

    logic bank;                                     // the active bank; writes go to !bank

    // ---- writes: decode the region ----------------------------------------------------------
    logic [3:0]  wreg;
    logic [15:0] woff;
    assign wreg = wr_a[19:16];
    assign woff = wr_a[15:0];
    logic wr_ok;
    assign wr_ok = wr_v && wr_a[31:20] == '0;
    logic        we_b, we_m, we_p, we_r;
    assign we_b = wr_ok && wreg == REG_B    && (32'(woff) >> NBL) < 32'd256;
    assign we_m = wr_ok && wreg == REG_MASK && (32'(woff) >> NBL) < 32'd5;
    assign we_p = wr_ok && wreg == REG_POS  && 32'(woff) < 32'(NPOS);
    assign we_r = wr_ok && wreg == REG_RULE && 32'(woff) < 32'(8 * NRULE);
    logic [7:0] wrow;                               // B row / mask number
    logic [WB-1:0] wword;
    logic [2:0]  wlane;
    assign wrow  = 8'(32'(woff) >> NBL);
    assign wword = woff[NBL-1:3];
    assign wlane = woff[2:0];

    // ---- the byte FIFO in front ------------------------------------------------------------------
    logic [7:0]  fq_d   [4];
    logic        fq_f   [4];
    logic [31:0] fq_o   [4];
    logic [1:0]  fq_wi, fq_ri;
    logic [2:0]  fq_n;
    logic        fq_pop;
    assign b_room = fq_n <= 3'd2;
    always_ff @(posedge clk) if (b_v) begin
        fq_d[fq_wi] <= b_d; fq_f[fq_wi] <= b_first; fq_o[fq_wi] <= b_off;
    end

    // ---- stage A: read B[c] ------------------------------------------------------------------------
    logic        s_v, s_first;                  // a byte's B row is on the RAM outputs
    logic [31:0] s_off;
    logic [NPOS-1:0] hv;                        // hits still to hand out
    logic        hv_any;
    assign hv_any = hv != '0;
    logic        consume, adv;
    assign consume = s_v && !hv_any;
    assign adv     = !s_v || consume;
    assign fq_pop  = adv && fq_n != 3'd0;

    logic [NPOS-1:0] Bc;
    for (genvar w = 0; w < NW; w++) begin : g_b
        ids_ram #(.W (64), .DEPTH (512)) u_b (
            .clk, .we (we_b && wword == WB'(w) ? 8'(1) << wlane : 8'd0), .waddr ({!bank, wrow}),
            .wdata ({8{wr_d}}), .ren (fq_pop), .raddr ({bank, fq_d[fq_ri]}), .rdata (Bc[64*w +: 64])
        );
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fq_wi <= '0; fq_ri <= '0; fq_n <= '0; s_v <= 1'b0; s_first <= 1'b0; s_off <= '0;
        end else begin
            if (b_v) fq_wi <= fq_wi + 1'b1;
            if (fq_pop) fq_ri <= fq_ri + 1'b1;
            fq_n <= fq_n + 3'(b_v) - 3'(fq_pop);
            if (adv) begin
                s_v <= fq_n != 3'd0;
                if (fq_n != 3'd0) begin s_first <= fq_f[fq_ri]; s_off <= fq_o[fq_ri]; end
            end
        end
    end

    // ---- the masks: shadow/active copies in a small RAM, the active ones in flip-flops -----------
    logic [NPOS-1:0] I, IA, R, A, M, F, L, D, done;
    logic            cp_rd, cp_q;               // a mask word read in flight
    logic [2:0]      cp_k, cp_kq;
    logic [WB-1:0]   cp_w, cp_wq;
    logic [1:0]      cp_st;                     // 0 idle, 1 copying, 2 derive F/L
    logic [63:0]     mq;
    ids_ram #(.W (64), .DEPTH (2 * 8 * NW), .STYLE ("distributed")) u_masks (
        .clk, .we (we_m ? 8'(1) << wlane : 8'd0), .waddr ({!bank, wrow[2:0], wword}), .wdata ({8{wr_d}}),
        .ren (cp_rd), .raddr ({bank, cp_k, cp_w}), .rdata (mq)
    );
    assign commit_busy = cp_st != 2'd0 || commit;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bank <= 1'b0; cp_st <= '0; cp_rd <= 1'b0; cp_q <= 1'b0; cp_k <= '0; cp_w <= '0; cp_kq <= '0; cp_wq <= '0;
            I <= '0; IA <= '0; R <= '0; A <= '0; M <= '0; F <= '0; L <= '0;
        end else begin
            cp_q  <= cp_rd;
            cp_kq <= cp_k;
            cp_wq <= cp_w;
            if (cp_q)
                case (cp_kq)
                    3'd0:    I[64*cp_wq +: 64]  <= mq;
                    3'd1:    IA[64*cp_wq +: 64] <= mq;
                    3'd2:    R[64*cp_wq +: 64]  <= mq;
                    3'd3:    A[64*cp_wq +: 64]  <= mq;
                    default: M[64*cp_wq +: 64]  <= mq;
                endcase
            case (cp_st)
                2'd0: if (commit) begin
                    bank <= !bank; cp_st <= 2'd1; cp_rd <= 1'b1; cp_k <= '0; cp_w <= '0;
                end
                2'd1: if (cp_rd) begin
                    if (cp_w == WB'(NW - 1)) begin
                        cp_w <= '0;
                        if (cp_k == 3'd4) cp_rd <= 1'b0;
                        else cp_k <= cp_k + 1'b1;
                    end else cp_w <= cp_w + 1'b1;
                end else if (!cp_q) cp_st <= 2'd2;
                default: begin
                    F <= A & ~(A >> 1);                        // the top of each optional run
                    L <= (A & ~(A << 1)) >> 1;                 // the position under each run
                    cp_st <= 2'd0;
                end
            endcase
        end
    end

    // ---- one step ------------------------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    logic [NPOS-1:0] E;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [NPOS-1:0] Dn, hit;
    ids_step #(.NPOS (NPOS), .SEG (64)) u_step (
        .D, .B (Bc), .first (s_first), .I, .IA, .R, .A, .F, .L, .E, .Dn
    );
    assign hit = Dn & M & ~done;
    assign st_d = D[64*st_w +: 64];

    // ---- hand the hits out, lowest position first ---------------------------------------------
    logic [NW-1:0]  seg_any;
    logic [WB-1:0]  seg;
    logic [63:0]    sw;
    logic [5:0]     sb;
    always_comb begin
        for (int s = 0; s < NW; s++) seg_any[s] = hv[64*s +: 64] != '0;
        seg = '0;
        for (int s = NW - 1; s >= 0; s--) if (seg_any[s]) seg = WB'(s);
        sw = hv[64*seg +: 64];
        sb = '0;
        for (int b = 63; b >= 0; b--) if (sw[b]) sb = 6'(b);
    end
    logic        e_v;
    logic [PB-1:0] e_p;
    logic [31:0] h_off, e_off;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            D <= '0; done <= '0; hv <= '0; h_off <= '0; e_v <= 1'b0; e_p <= '0; e_off <= '0;
        end else begin
            e_v <= 1'b0;
            if (consume) begin
                D     <= Dn;
                hv    <= hit;
                done  <= done | hit;
                h_off <= s_off;
            end else if (hv_any) begin
                hv[64*seg +: 64] <= sw & (sw - 64'd1);
                e_v   <= 1'b1;
                e_p   <= {seg, sb};
                e_off <= h_off;
            end
            if (pkt_start) done <= '0;
            if (d_clear) D <= '0;
            if (ld_v) D[64*ld_w +: 64] <= ld_d;
        end
    end

    // ---- reporter: posmap -> rule -> filter -> alert ----------------------------------------------------
    logic [7:0]  pq;                            // the hit position's rule slot
    /* verilator lint_off UNUSEDSIGNAL */
    logic [63:0] rq;                            // that slot's entry (two padding bytes)
    /* verilator lint_on UNUSEDSIGNAL */
    logic        r1_v, r2_v;
    logic [31:0] r1_off, r2_off;
    logic [7:0]  r2_r;
    ids_ram #(.W (8), .DEPTH (2 * NPOS)) u_pos (
        .clk, .we (we_p), .waddr ({!bank, woff[PB-1:0]}), .wdata (wr_d),
        .ren (e_v), .raddr ({bank, e_p}), .rdata (pq)
    );
    ids_ram #(.W (64), .DEPTH (2 * NRULE)) u_rules (
        .clk, .we (we_r ? 8'h80 >> woff[2:0] : 8'd0), .waddr ({!bank, woff[10:3]}), .wdata ({8{wr_d}}),
        .ren (r1_v), .raddr ({bank, pq}), .rdata (rq)
    );
    logic [NRULE-1:0] reported;
    logic [15:0] r_id, r_port;
    logic [7:0]  r_proto;
    assign {r_id, r_proto} = rq[63:40];
    assign r_port = rq[31:16];
    logic pass;
    assign pass = (r_proto == 8'd0 || r_proto == pkt.proto) &&
                  (r_port == 16'd0 || r_port == pkt.sport || r_port == pkt.dport) && !reported[r2_r];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r1_v <= 1'b0; r2_v <= 1'b0; r1_off <= '0; r2_off <= '0; r2_r <= '0; reported <= '0;
            a_v <= 1'b0; a_d <= '0;
        end else begin
            r1_v   <= e_v;
            r1_off <= e_off;
            r2_v   <= r1_v;
            r2_off <= r1_off;
            r2_r   <= pq;
            a_v    <= r2_v && pass;
            if (r2_v && pass) begin
                reported[r2_r] <= 1'b1;
                a_d <= '{kind: K_RULE, proto: pkt.proto, rid: r_id, sip: pkt.sip, dip: pkt.dip,
                         sport: pkt.sport, dport: pkt.dport, off: r2_off, fno: pkt.fno};
            end
            if (pkt_start) reported <= '0;
        end
    end

    assign idle = fq_n == 3'd0 && !s_v && !hv_any && !e_v && !r1_v && !r2_v && !a_v && !commit_busy;
endmodule
