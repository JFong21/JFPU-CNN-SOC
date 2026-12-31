// The polynomial unit: 18 slots of 256 coefficients mod q (a block RAM each, 128 words of two
// 12-bit coefficients, the even one in [11:0]) and every job on them (model/mk_hw.py):
//
//   CBD sd          SamplePolyCBD_eta from the hash stream (a byte a take), written or added
//                   (md[0]) to sd
//   MACA sd, sa     sd (+)= A^ o sa, A^'s coefficients sampled from the SHAKE128 stream as they
//                   come (SampleNTT, 3 bytes a take); md[0] = first (no add)
//   MAC sd, sa, sb  sd (+)= sb o sa
//   ADD/SUB sd      sd = sa +/- sb
//   NTT/INTT sa     in place; INTT then multiplies by 128^-1 = 3303 (a pass of its own)
//   UNPACK sd       bytes from the byte memory (port A) at a0 -> d-bit values -> raw (ByteDecode12,
//                   reduced, >= q flagged), Decompress_d, or Decompress_1 added to sd (m)
//   PACK sa         raw or Compress_d (md[0]) -> d-bit values -> bytes to the byte memory at a0
//                   (port A); md[1]: also written at a1 (port B); md[2]: compared with the bytes
//                   at a1 (port B), a difference sets the flag (set_diff)
//
// Streaming jobs go a word (two coefficients) a clock through one pipeline: issue (all slots'
// port A read the word), +2 the operands, the base-case multiply (5 products, 3 Barrett
// reductions), +11 the result written on port B of sd (or into the packer's queue). The NTT reads
// a pair of words on even clocks and writes them back 9 clocks later (odd), so its reads and writes
// never share a clock: two butterflies every two clocks, a layer in 128 clocks.
module mk_poly import mk_pkg::*; #(
    parameter int NS = 18
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic [4:0]  op,
    input  logic [7:0]  md,
    input  logic [4:0]  sa,
    input  logic [4:0]  sb,
    input  logic [4:0]  sd,
    input  logic [3:0]  d,
    input  logic [14:0] a0,
    input  logic [14:0] a1,
    output logic        done,
    output logic        set_mod,
    output logic        set_diff,
    // the hash unit's stream
    input  logic        s_valid,
    input  logic [23:0] s_data,
    output logic        s_take,
    // byte memory port A (UNPACK reads, PACK writes) and port B (PACK's second write or compare)
    output logic        pa_re,
    output logic        pa_we,
    output logic [14:0] pa_addr,
    output logic [7:0]  pa_wdata,
    input  logic [7:0]  pa_rdata,
    output logic        pb_re,
    output logic        pb_we,
    output logic [14:0] pb_addr,
    output logic [7:0]  pb_wdata,
    input  logic [7:0]  pb_rdata
);
`include "mk_tables.svh"
    localparam logic [11:0] QQ = 12'd3329;

    function automatic logic [11:0] addq(input logic [11:0] x, input logic [11:0] y);
        logic [12:0] s;
        s = 13'(x) + 13'(y);
        return (s >= 13'(QQ)) ? 12'(s - 13'(QQ)) : s[11:0];
    endfunction
    function automatic logic [11:0] subq(input logic [11:0] x, input logic [11:0] y);
        return (x >= y) ? x - y : 12'(13'(x) + 13'(QQ) - 13'(y));
    endfunction

    // ---- job registers ----------------------------------------------------------------------------
    logic        busy;
    logic [4:0]  rop;
    logic [7:0]  rmd;
    logic [4:0]  rsa, rsb, rsd;
    logic [3:0]  rd;
    logic [14:0] ra0, ra1;
    wire is_ntt  = rop == OP_NTT || rop == OP_INTT;
    wire is_pack = rop == OP_PACK;

    // ---- the slots ----------------------------------------------------------------------------------
    logic [6:0]  addr_a, addr_b;
    logic [23:0] din_a, din_b;
    logic [NS-1:0] we_a, we_b;
    logic [23:0] dout_a [NS];
    logic [23:0] dout_b [NS];
    for (genvar g = 0; g < NS; g++) begin : g_slot
        mk_sram #(.W (24), .D (128)) u_ram (
            .clk, .we_a (we_a[g]), .addr_a, .din_a, .dout_a (dout_a[g]),
            .we_b (we_b[g]), .addr_b, .din_b, .dout_b (dout_b[g])
        );
    end

    // ================================================================================================
    // word sources: the CBD sampler, the SampleNTT sampler, the unpacker (each gives at most a word a
    // clock, and the issue stage takes every word the clock it comes)
    // ================================================================================================
    logic        src_v;
    logic [23:0] src_w;
    logic [7:0]  wi;                     // words issued
    logic        issue;

    // ---- CBD ----
    logic        cb_on;
    logic [23:0] cb_acc;
    logic [4:0]  cb_n;
    logic [7:0]  cb_t;                   // bytes taken
    logic        cb_v;
    logic [23:0] cb_w;
    wire  [7:0]  cb_need = rd[1:0] == 2'd3 ? 8'd192 : 8'd128;     // 64 eta bytes
    wire  [4:0]  cb_wb   = rd[1:0] == 2'd3 ? 5'd12 : 5'd8;        // bits a word (4 eta)
    wire         cb_emit = cb_on && cb_n >= cb_wb;
    wire         cb_take = cb_on && s_valid && cb_t != cb_need && cb_n <= 5'd16;
    function automatic logic [11:0] cbd1(input logic [5:0] b, input logic three);
        logic [1:0] x, y;
        if (three) begin
            x = 2'(b[0]) + 2'(b[1]) + 2'(b[2]);
            y = 2'(b[3]) + 2'(b[4]) + 2'(b[5]);
        end else begin
            x = 2'(b[0]) + 2'(b[1]);
            y = 2'(b[2]) + 2'(b[3]);
        end
        return (x >= y) ? 12'(x - y) : 12'(13'(QQ) - 13'(y - x));
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cb_acc <= '0; cb_n <= '0; cb_t <= '0; cb_v <= 1'b0; cb_w <= '0;
        end else begin
            cb_v <= 1'b0;
            if (start) begin
                cb_acc <= '0; cb_n <= '0; cb_t <= '0;
            end else begin
                automatic logic [23:0] a = cb_acc;
                automatic logic [4:0]  n = cb_n;
                if (cb_emit) begin
                    cb_v <= 1'b1;
                    if (rd[1:0] == 2'd3) cb_w <= {cbd1(a[11:6], 1'b1), cbd1(a[5:0], 1'b1)};
                    else                 cb_w <= {cbd1({2'b0, a[7:4]}, 1'b0), cbd1({2'b0, a[3:0]}, 1'b0)};
                    a = a >> cb_wb;
                    n = n - cb_wb;
                end
                if (cb_take) begin
                    a = a | (24'(s_data[7:0]) << n);
                    n = n + 5'd8;
                    cb_t <= cb_t + 1'b1;
                end
                cb_acc <= a; cb_n <= n;
            end
        end
    end

    // ---- SampleNTT (FIPS 203 Algorithm 7) ----
    logic        sm_on;
    logic [8:0]  sm_cnt;                 // coefficients accepted
    logic        sm_pv;                  // a coefficient waits for its pair
    logic [11:0] sm_p;
    logic        sm_v;
    logic [23:0] sm_w;
    wire         sm_take = sm_on && s_valid && sm_cnt != 9'd256;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sm_cnt <= '0; sm_pv <= 1'b0; sm_p <= '0; sm_v <= 1'b0; sm_w <= '0;
        end else begin
            sm_v <= 1'b0;
            if (start) begin
                sm_cnt <= '0; sm_pv <= 1'b0;
            end else if (sm_take) begin
                automatic logic [11:0] d1 = {s_data[11:8], s_data[7:0]};
                automatic logic [11:0] d2 = {s_data[23:16], s_data[15:12]};
                automatic logic        ok1 = d1 < QQ;
                automatic logic        ok2 = d2 < QQ && (sm_cnt + 9'(ok1)) != 9'd256;
                sm_cnt <= sm_cnt + 9'(ok1) + 9'(ok2);
                case ({sm_pv, ok1, ok2})
                    3'b001: begin sm_pv <= 1'b1; sm_p <= d2; end
                    3'b010: begin sm_pv <= 1'b1; sm_p <= d1; end
                    3'b011: begin sm_v <= 1'b1; sm_w <= {d2, d1}; end
                    3'b101: begin sm_v <= 1'b1; sm_w <= {d2, sm_p}; sm_pv <= 1'b0; end
                    3'b110: begin sm_v <= 1'b1; sm_w <= {d1, sm_p}; sm_pv <= 1'b0; end
                    3'b111: begin sm_v <= 1'b1; sm_w <= {d1, sm_p}; sm_p <= d2; end
                    default: ;
                endcase
            end
        end
    end
    assign s_take = cb_take || sm_take;

    // ---- unpacker ----
    logic        un_on;
    logic [31:0] un_acc;
    logic [5:0]  un_n;
    logic [8:0]  un_rd;                  // bytes requested
    logic        un_pend;                // a byte arrives this clock
    logic [8:0]  un_c;                   // coefficients out
    logic        un_cv;                  // a coefficient in the processing stage
    logic [11:0] un_cr;
    logic        un_lane;
    logic [11:0] un_lo;
    logic        un_v;
    logic [23:0] un_w;
    wire  [8:0]  un_need = {rd, 5'd0};   // 32 d bytes
    wire         un_req  = un_on && un_rd != un_need && un_n <= 6'd16;
    wire         un_emit = un_on && un_c != 9'd256 && un_n >= 6'(rd);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            un_acc <= '0; un_n <= '0; un_rd <= '0; un_pend <= 1'b0; un_c <= '0; un_cv <= 1'b0; un_cr <= '0;
            un_lane <= 1'b0; un_lo <= '0; un_v <= 1'b0; un_w <= '0;
        end else begin
            un_v <= 1'b0;
            un_pend <= un_req;
            un_cv <= 1'b0;
            if (start) begin
                un_acc <= '0; un_n <= '0; un_rd <= '0; un_c <= '0; un_lane <= 1'b0;
            end else begin
                automatic logic [31:0] a = un_acc;
                automatic logic [5:0]  n = un_n;
                if (un_emit) begin
                    un_cv <= 1'b1;
                    un_cr <= 12'(a & ((32'd1 << rd) - 1));
                    a = a >> rd;
                    n = n - 6'(rd);
                    un_c <= un_c + 1'b1;
                end
                if (un_pend) begin
                    a = a | (32'(pa_rdata) << n);
                    n = n + 6'd8;
                end
                if (un_req) un_rd <= un_rd + 1'b1;
                un_acc <= a; un_n <= n;
                // processing: raw (reduced), or Decompress_d = (2 q y + 2^d) >> (d + 1)
                if (un_cv) begin
                    automatic logic [11:0] c;
                    if (rmd == U_RAW) c = (un_cr >= QQ) ? un_cr - QQ : un_cr;
                    else c = 12'((25'(un_cr) * 25'd6658 + (25'd1 << rd)) >> (rd + 4'd1));
                    un_lane <= !un_lane;
                    if (!un_lane) un_lo <= c;
                    else begin un_v <= 1'b1; un_w <= {c, un_lo}; end
                end
            end
        end
    end
    assign set_mod = un_cv && rmd == U_RAW && un_cr >= QQ;

    always_comb begin
        case (rop)
            OP_CBD:    begin src_v = cb_v; src_w = cb_w; end
            OP_MACA:   begin src_v = sm_v; src_w = sm_w; end
            OP_UNPACK: begin src_v = un_v; src_w = un_w; end
            default:   begin src_v = 1'b1; src_w = '0; end
        endcase
    end

    // ================================================================================================
    // the streaming pipeline
    // ================================================================================================
    logic [4:0]  credits;                // packer queue entries not yet spoken for
    logic        pk_pop;
    assign issue = busy && !is_ntt && wi != 8'd128 && src_v && (!is_pack || credits != 5'd0);

    // +1: the slots read; +2 (e0): operands
    logic        v1, v2;
    logic [6:0]  w1, w2;
    logic [23:0] sw1, sw2, qa, qb, qd;
    // e0 -> e8 delay lines; the final add at e8 -> e9
    localparam int DL = 8;
    logic [DL:1] dv;
    logic [6:0]  dw [DL+1];
    logic [23:0] dx [DL+1];
    logic [23:0] dy [DL+1];
    // base case: e1 products, e4 r11 and c1, e5 r11 * gamma, e8 c0
    logic [23:0] m00, m11, m01, m10;
    logic [23:0] m00_d [5];
    logic [11:0] g_d [5];
    logic [11:0] r11, c1r, c0r, c1_5, c1_6, c1_7, c1_8;
    logic [23:0] pg;
    mk_red u_r11 (.clk, .x (25'(m11)), .r (r11));
    mk_red u_r1  (.clk, .x (25'(m01) + 25'(m10)), .r (c1r));
    mk_red u_r0  (.clk, .x (25'(pg) + 25'(m00_d[4])), .r (c0r));
    logic        v9;
    logic [6:0]  w9;
    logic [23:0] res9;
    wire mac = rop == OP_MAC || rop == OP_MACA;
    wire wsub = rop == OP_SUB;
    always_ff @(posedge clk) begin
        w1 <= wi[6:0]; sw1 <= src_w;
        w2 <= w1; sw2 <= sw1;
        qa <= dout_a[rsa]; qb <= dout_a[rsb]; qd <= dout_a[rsd];
        // e1
        begin
            automatic logic [23:0] x = (rop == OP_MACA) ? sw2 : qb;
            m00 <= 24'(x[11:0]) * 24'(qa[11:0]);
            m11 <= 24'(x[23:12]) * 24'(qa[23:12]);
            m01 <= 24'(x[11:0]) * 24'(qa[23:12]);
            m10 <= 24'(x[23:12]) * 24'(qa[11:0]);
        end
        m00_d[1] <= m00; m00_d[2] <= m00_d[1]; m00_d[3] <= m00_d[2]; m00_d[4] <= m00_d[3];
        g_d[1] <= mk_gamma(w2); g_d[2] <= g_d[1]; g_d[3] <= g_d[2]; g_d[4] <= g_d[3];
        pg <= 24'(r11) * 24'(g_d[4]);     // e5
        c1_5 <= c1r; c1_6 <= c1_5; c1_7 <= c1_6; c1_8 <= c1_7;
        // the operands of the final add, from e0
        dw[1] <= w2;
        case (rop)
            OP_ADD, OP_SUB: begin dx[1] <= qa; dy[1] <= qb; end
            OP_CBD:         begin dx[1] <= sw2; dy[1] <= rmd[0] ? qd : 24'd0; end
            OP_UNPACK:      begin dx[1] <= sw2; dy[1] <= (rmd == U_MSG) ? qd : 24'd0; end
            default:        begin dx[1] <= 24'd0; dy[1] <= rmd[0] ? 24'd0 : qd; end     // MAC, MACA
        endcase
        for (int i = 2; i <= DL; i++) begin dw[i] <= dw[i-1]; dx[i] <= dx[i-1]; dy[i] <= dy[i-1]; end
        // e9
        begin
            automatic logic [23:0] x = mac ? {c1_8, c0r} : dx[DL];
            w9 <= dw[DL];
            res9 <= wsub ? {subq(x[23:12], dy[DL][23:12]), subq(x[11:0], dy[DL][11:0])}
                         : {addq(x[23:12], dy[DL][23:12]), addq(x[11:0], dy[DL][11:0])};
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v1 <= 1'b0; v2 <= 1'b0; dv <= '0; v9 <= 1'b0; end
        else begin
            v1 <= issue; v2 <= v1;
            dv <= {dv[DL-1:1], v2};
            v9 <= dv[DL] && !is_pack;
        end
    end
    // (c1r comes out of u_r1 at e4; c1_8 is it at e8, beside c0r)

    // ---- PACK: compress (e1, e2) into the queue ----
    logic        pc1, pc2;
    logic [48:0] pp0, pp1;
    logic [23:0] raw1, raw2;
    logic [11:0] cv0, cv1;
    always_ff @(posedge clk) begin
        // Compress_d(x) = floor((2^(d+1) x + q) / 2q) mod 2^d; the division is a multiply by
        // ceil(2^37 / 6658) and a shift (exact below 2^24: test_model.py)
        pp0 <= 49'((24'(qa[11:0]) << (rd + 4'd1)) + 24'd3329) * 49'd20642679;
        pp1 <= 49'((24'(qa[23:12]) << (rd + 4'd1)) + 24'd3329) * 49'd20642679;
        raw1 <= qa;
        raw2 <= raw1;
        cv0 <= 12'((pp0 >> 37) & ((49'd1 << rd) - 1));
        cv1 <= 12'((pp1 >> 37) & ((49'd1 << rd) - 1));
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin pc1 <= 1'b0; pc2 <= 1'b0; end
        else begin pc1 <= v2 && is_pack; pc2 <= pc1; end
    // queue: 16 words of two values
    logic [23:0] fq [16];
    logic [3:0]  fq_w, fq_r;
    logic [4:0]  fq_n;
    wire         fq_push = pc2;
    wire  [23:0] fq_din  = rmd[P_COMP] ? {cv1, cv0} : raw2;
    always_ff @(posedge clk) if (fq_push) fq[fq_w] <= fq_din;

    // ---- the packer: values -> bytes, a byte a clock ----
    logic [31:0] pk_acc;
    logic [5:0]  pk_n;
    logic [8:0]  pk_bo;                  // bytes out
    logic        pk_cmp;                 // a compare read is out
    logic [7:0]  pk_cb;
    wire  [8:0]  pk_need = {rd, 5'd0};
    wire         pk_emit = busy && is_pack && pk_n >= 6'd8 && pk_bo != pk_need;
    wire  [5:0]  pk_n1   = pk_emit ? pk_n - 6'd8 : pk_n;
    assign pk_pop = busy && is_pack && fq_n != 5'd0 && (7'(pk_n1) + 7'({rd, 1'b0}) <= 7'd32);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pk_acc <= '0; pk_n <= '0; pk_bo <= '0; pk_cmp <= 1'b0; pk_cb <= '0;
            fq_w <= '0; fq_r <= '0; fq_n <= '0; credits <= 5'd16;
        end else begin
            pk_cmp <= 1'b0;
            if (start) begin
                pk_acc <= '0; pk_n <= '0; pk_bo <= '0; fq_w <= '0; fq_r <= '0; fq_n <= '0; credits <= 5'd16;
            end else begin
                automatic logic [31:0] a = pk_emit ? pk_acc >> 8 : pk_acc;
                if (pk_pop) begin
                    automatic logic [23:0] e = fq[fq_r];
                    automatic logic [31:0] m = (32'd1 << rd) - 1;
                    automatic logic [31:0] two = ((32'(e[23:12]) & m) << rd) | (32'(e[11:0]) & m);
                    a = a | (two << pk_n1);
                    fq_r <= fq_r + 1'b1;
                end
                pk_acc <= a;
                pk_n <= pk_n1 + (pk_pop ? 6'({rd, 1'b0}) : 6'd0);
                if (pk_emit) begin
                    pk_bo <= pk_bo + 1'b1;
                    pk_cmp <= rmd[P_CMP];
                    pk_cb <= pk_acc[7:0];
                end
                fq_w <= fq_w + 4'(fq_push);
                fq_n <= fq_n + 5'(fq_push) - 5'(pk_pop);
                credits <= credits - 5'(issue && is_pack) + 5'(pk_pop);
            end
        end
    end
    assign set_diff = pk_cmp && pb_rdata != pk_cb;

    // ================================================================================================
    // the NTT: layers of 64 word pairs, reads on even clocks, writes 9 clocks later
    // ================================================================================================
    typedef enum logic [1:0] {N_IDLE, N_RUN, N_DRAIN} nst_t;
    nst_t        nst;
    logic [2:0]  nl;                     // layer
    logic        nsc;                    // the INTT's scale pass
    logic [6:0]  nc;                     // clock in the layer (pairs on even clocks; the scale pass a word a clock)
    logic        nfwd;
    // read
    logic        nr;
    logic [6:0]  nw1, nw2;
    logic [6:0]  nzi;
    always_comb begin
        automatic logic [5:0] p = nc[6:1];
        automatic logic [2:0] lg = nfwd ? 3'(6 - int'(nl)) : nl;     // log2 of the word distance D
        automatic logic [6:0] dd = 7'd1 << lg;
        nr  = nst == N_RUN && (nsc || !nc[0]);
        nw1 = nsc ? nc : 7'((7'(p >> lg) << (lg + 1)) | (7'(p) & (dd - 7'd1)));
        nw2 = nsc ? nc : nw1 + dd;
        nzi = nfwd ? 7'((8'd1 << nl) + 8'(p >> lg)) : 7'((8'd128 >> nl) - 8'd1 - 8'(p >> lg));
    end
    logic        nv1, nv2, nsc1, nsc2;
    logic [6:0]  nw1_1, nw2_1, nw1_2, nw2_2;
    logic [11:0] nz1, nz2;
    logic [23:0] na, nb;
    // butterfly lanes: e1 x and s, e2 product, e5 t, e6 the results, e7 the write
    logic [7:1]  bv;
    logic [7:1]  bsc;
    logic [6:0]  bw1 [8];
    logic [6:0]  bw2 [8];
    logic [23:0] ba [7];                 // A delayed (e1..e5)
    logic [23:0] bs [7];                 // A + B delayed
    logic [23:0] bx;
    logic [11:0] bt0, bt1;
    logic [23:0] ra6, rb6, ra7, rb7;
    logic [23:0] bpx0, bpx1;
    mk_red u_bt0 (.clk, .x (25'(bpx0)), .r (bt0));
    mk_red u_bt1 (.clk, .x (25'(bpx1)), .r (bt1));
    logic [11:0] bz1;
    always_ff @(posedge clk) begin
        nsc1 <= nsc; nw1_1 <= nw1; nw2_1 <= nw2; nz1 <= nsc ? 12'd3303 : mk_zeta(nzi);
        nsc2 <= nsc1; nw1_2 <= nw1_1; nw2_2 <= nw2_1; nz2 <= nz1;
        na <= dout_a[rsa]; nb <= dout_b[rsa];
        // e1
        bsc[1] <= nsc2; bw1[1] <= nw1_2; bw2[1] <= nw2_2; bz1 <= nz2;
        ba[1] <= na;
        bs[1] <= {addq(na[23:12], nb[23:12]), addq(na[11:0], nb[11:0])};
        if (nsc2)      bx <= na;
        else if (nfwd) bx <= nb;
        else           bx <= {subq(nb[23:12], na[23:12]), subq(nb[11:0], na[11:0])};
        // e2: the products (reduced e2 -> e5)
        bpx0 <= 24'(bz1) * 24'(bx[11:0]);
        bpx1 <= 24'(bz1) * 24'(bx[23:12]);
        for (int i = 2; i <= 7; i++) begin bsc[i] <= bsc[i-1]; bw1[i] <= bw1[i-1]; bw2[i] <= bw2[i-1]; end
        for (int i = 2; i <= 6; i++) begin ba[i] <= ba[i-1]; bs[i] <= bs[i-1]; end
        // e6: (bt0/bt1 from the reducers fed at e2 -> out after e5)
        if (bsc[5] || !nfwd) begin
            ra6 <= bs[5]; rb6 <= {bt1, bt0};
        end else begin
            ra6 <= {addq(ba[5][23:12], bt1), addq(ba[5][11:0], bt0)};
            rb6 <= {subq(ba[5][23:12], bt1), subq(ba[5][11:0], bt0)};
        end
        ra7 <= ra6; rb7 <= rb6;
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin nv1 <= 1'b0; nv2 <= 1'b0; bv <= '0; end
        else begin nv1 <= nr; nv2 <= nv1; bv <= {bv[6:1], nv2}; end
    wire nwrb = bv[7];
    wire nwra = bv[7] && !bsc[7];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            nst <= N_IDLE; nl <= '0; nsc <= 1'b0; nc <= '0; nfwd <= 1'b1;
        end else begin
            if (start && (op == OP_NTT || op == OP_INTT)) begin
                nst <= N_RUN; nl <= '0; nsc <= 1'b0; nc <= '0; nfwd <= op == OP_NTT;
            end else case (nst)
                N_RUN: begin
                    nc <= nc + 1'b1;
                    if (nc == 7'd127) nst <= N_DRAIN;
                end
                N_DRAIN: if (!nv1 && !nv2 && bv == '0) begin
                    nc <= '0;
                    if (nsc) nst <= N_IDLE;
                    else if (nl == 3'd6) begin
                        if (nfwd) nst <= N_IDLE;
                        else begin nsc <= 1'b1; nst <= N_RUN; end
                    end else begin
                        nl <= nl + 1'b1; nst <= N_RUN;
                    end
                end
                default: ;
            endcase
        end
    end

    // ---- the slots' ports ---------------------------------------------------------------------------
    always_comb begin
        we_a = '0; we_b = '0;
        din_a = ra7; din_b = rb7;
        if (is_ntt) begin
            addr_a = nwra ? bw1[7] : nw1;
            addr_b = nwrb ? bw2[7] : nw2;
            if (nwra) we_a[rsa] = 1'b1;
            if (nwrb) we_b[rsa] = 1'b1;
        end else begin
            addr_a = wi[6:0];
            addr_b = w9;
            din_b  = res9;
            if (v9) we_b[rsd] = 1'b1;
        end
    end

    // ---- byte memory ports ----------------------------------------------------------------------------
    assign pa_re    = un_req;
    assign pa_we    = pk_emit;
    assign pa_addr  = pk_emit ? ra0 + 15'(pk_bo) : ra0 + 15'(un_rd);
    assign pa_wdata = pk_acc[7:0];
    assign pb_we    = pk_emit && rmd[P_DUAL];
    assign pb_re    = pk_emit && rmd[P_CMP];
    assign pb_addr  = ra1 + 15'(pk_bo);
    assign pb_wdata = pk_acc[7:0];

    // ---- job control --------------------------------------------------------------------------------------
    wire pipe_empty = !v1 && !v2 && dv == '0 && !v9 && !pc1 && !pc2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0; rop <= '0; rmd <= '0; rsa <= '0; rsb <= '0; rsd <= '0; rd <= '0; ra0 <= '0; ra1 <= '0;
            wi <= '0; done <= 1'b0; cb_on <= 1'b0; sm_on <= 1'b0; un_on <= 1'b0;
        end else begin
            done <= 1'b0;
            if (start) begin
                busy <= 1'b1; rop <= op; rmd <= md; rsa <= sa; rsb <= sb; rsd <= sd; rd <= d; ra0 <= a0; ra1 <= a1;
                wi <= '0;
                cb_on <= op == OP_CBD; sm_on <= op == OP_MACA; un_on <= op == OP_UNPACK;
            end else if (busy) begin
                if (issue) wi <= wi + 1'b1;
                if (is_ntt) begin
                    if (nst == N_IDLE) begin busy <= 1'b0; done <= 1'b1; end
                end else if (wi == 8'd128 && pipe_empty && (!is_pack || (pk_bo == pk_need && !pk_cmp))) begin
                    busy <= 1'b0; done <= 1'b1;
                    cb_on <= 1'b0; sm_on <= 1'b0; un_on <= 1'b0;
                end
            end
        end
    end
endmodule
