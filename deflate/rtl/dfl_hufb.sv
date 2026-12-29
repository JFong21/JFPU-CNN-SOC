// Huffman code lengths from symbol counts, the model's code_lengths() exactly:
//   1. gather the used symbols (count != 0) as (count, symbol); fewer than two used: add
//      symbol 0 or 1 with count 1 (as zlib)
//   2. sort ascending by (count, symbol): bottom-up merge sort, one element a clock a pass
//   3. Moffat-Katajainen in-place minimum-redundancy lengths over the sorted counts
//   4. count the lengths, longer than maxlen counted as maxlen, then miniz's fix-up until the
//      Kraft sum is exactly 1
//   5. hand the lengths out longest first along the sorted order (rarest symbol first)
// The counts are read through f_addr/f_data (an asynchronous read of the caller's table), the
// lengths written through l_we/l_addr/l_len (only symbols that get a code: the caller clears
// the length table first). About 9n + n log2 n clocks for n used symbols.
module dfl_hufb #(
    parameter int FW = 14,           // count width
    parameter int KW = 17            // key width inside (sums of counts, indices)
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          start,
    input  logic [8:0]    base,      // the table's first entry
    input  logic [8:0]    n,         // symbols in the table (2..286)
    input  logic [3:0]    maxlen,    // 15 or 7
    output logic          done,      // one clock, when the last length is written
    output logic [8:0]    f_addr,
    input  logic [FW-1:0] f_data,
    output logic          l_we,
    output logic [8:0]    l_addr,
    output logic [3:0]    l_len
);
    typedef enum logic [4:0] {
        H_IDLE, H_GATHER, H_PAD0, H_PAD1, H_PAIR, H_MERGE, H_PASS, H_COPY,
        H_M0, H_MA, H_MB, H_MC, H_MD, H_ME, H_MF, H_MG, H_MH, H_CNT, H_TOT, H_E1, H_E2,
        H_ASG
    } hst_t;
    hst_t st;

    // sort arrays (ping-pong) of {key, symbol}, the key array for Moffat
    logic [KW+8:0] sa [512];
    logic [KW+8:0] sb [512];
    // K (Moffat's keys) is read at four addresses at once: one LUT RAM copy per reader (below)
    logic          ping;             // 1: the data is in sb
    logic [8:0]    m;                // entries
    logic [8:0]    i, a, aend, b, bend, o, w, first_sym;
    logic [9:0]    pair;             // next pair's start (may pass m)

    // async reads
    logic [KW+8:0] ra, rb;
    assign ra = ping ? sb[a] : sa[a];
    assign rb = ping ? sb[b] : sa[b];
    logic take_a;
    assign take_a = a < aend && (b >= bend || ra <= rb);

    // Moffat state
    logic [9:0]    root, leaf, nxt;  // root goes to -1 at the end (signed in the last phase)
    logic [KW-1:0] t;
    logic [9:0]    avbl, used, dpth;
    logic [KW-1:0] kr, kl, kp, kn;   // K[root], K[leaf] (K[i] while counting), K[nxt], K[K[nxt]]

    // length counts
    logic [9:0]  num [32];
    logic [24:0] total;
    logic [4:0]  j;
    logic [4:0]  kd;                 // a depth, clamped to maxlen
    assign kd = (kl > KW'(maxlen)) ? 5'(maxlen) : 5'(kl);
    logic [KW+8:0] srt;              // the sorted array, read at i
    assign srt = ping ? sb[i] : sa[i];

    assign f_addr = base + i;
    assign l_addr = base + srt[8:0];
    assign l_len  = j[3:0];
    assign l_we   = st == H_ASG && j != '0 && num[j] != '0;

    // writes to the sort arrays and K: one write port each, the address and data muxed by state
    // (so they map to distributed RAM, not flip-flops)
    logic          sa_we, sb_we, k_we;
    logic [8:0]    sa_wa, k_wa;
    logic [KW+8:0] sa_wd, sb_wd;
    logic [KW-1:0] k_wd;
    always_comb begin
        sa_we = 1'b0; sa_wa = m; sa_wd = {KW'(f_data), i};
        sb_we = 1'b0; sb_wd = take_a ? ra : rb;
        k_we = 1'b0; k_wa = root[8:0]; k_wd = KW'(nxt);
        case (st)
            H_GATHER: sa_we = f_data != '0;
            H_PAD0: begin
                sa_we = m <= 9'd1;
                sa_wa = m == '0 ? 9'd0 : 9'd1;
                sa_wd = m == '0 ? {KW'(1), 9'd0} : {KW'(1), (first_sym == '0) ? 9'd1 : 9'd0};
            end
            H_PAD1: begin sa_we = 1'b1; sa_wa = 9'd1; sa_wd = {KW'(1), 9'd1}; end
            H_MERGE: if (a < aend || b < bend) begin
                sa_we = ping; sb_we = !ping; sa_wa = o; sa_wd = take_a ? ra : rb;
            end
            H_COPY: begin k_we = 1'b1; k_wa = i; k_wd = srt[KW+8:9]; end
            H_M0:   begin k_we = 1'b1; k_wa = '0; k_wd = kr + kl; end   // root 0, leaf 1
            H_MA:   k_we = leaf >= {1'b0, m} || kr < kl;
            H_MB:   k_we = leaf >= {1'b0, m} || (root < nxt && kr < kl);
            H_MC:   begin k_we = 1'b1; k_wa = nxt[8:0]; k_wd = t; end
            H_MD:   begin k_we = 1'b1; k_wa = m - 9'd2; k_wd = '0; end
            H_ME:   begin k_we = 1'b1; k_wa = nxt[8:0]; k_wd = kn + 1'b1; end
            H_MH:   begin k_we = avbl > used; k_wa = nxt[8:0]; k_wd = KW'(dpth); end
            default: ;
        endcase
    end
    always_ff @(posedge clk) begin
        if (sa_we) sa[sa_wa] <= sa_wd;
        if (sb_we) sb[o] <= sb_wd;
    end
    dfl_lram #(.W (KW)) u_kr (.clk, .we (k_we), .waddr (k_wa), .wdata (k_wd),
        .raddr (root[8:0]), .rdata (kr));
    dfl_lram #(.W (KW)) u_kl (.clk, .we (k_we), .waddr (k_wa), .wdata (k_wd),
        .raddr (st == H_CNT ? i : leaf[8:0]), .rdata (kl));
    dfl_lram #(.W (KW)) u_kp (.clk, .we (k_we), .waddr (k_wa), .wdata (k_wd),
        .raddr (nxt[8:0]), .rdata (kp));
    dfl_lram #(.W (KW)) u_kn (.clk, .we (k_we), .waddr (k_wa), .wdata (k_wd),
        .raddr (kp[8:0]), .rdata (kn));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= H_IDLE; done <= 1'b0; ping <= 1'b0; m <= '0; i <= '0; a <= '0; aend <= '0;
            b <= '0; bend <= '0; o <= '0; w <= '0; first_sym <= '0; pair <= '0; root <= '0;
            leaf <= '0; nxt <= '0; t <= '0; avbl <= '0; used <= '0; dpth <= '0; total <= '0;
            j <= '0;
            for (int k = 0; k < 32; k++) num[k] <= '0;
        end else begin
            done <= 1'b0;
            case (st)
                H_IDLE: if (start) begin
                    i <= '0; m <= '0; ping <= 1'b0;
                    for (int k = 0; k < 32; k++) num[k] <= '0;
                    st <= H_GATHER;
                end
                H_GATHER: begin
                    if (f_data != '0) begin
                        m <= m + 9'd1;
                        if (m == '0) first_sym <= i;
                    end
                    i <= i + 9'd1;
                    if (i == n - 9'd1) st <= H_PAD0;
                end
                H_PAD0: begin
                    if (m == '0) st <= H_PAD1;
                    else begin
                        if (m == 9'd1) m <= 9'd2;
                        w <= 9'd1; pair <= '0; st <= H_PAIR;
                    end
                end
                H_PAD1: begin m <= 9'd2; w <= 9'd1; pair <= '0; st <= H_PAIR; end
                // merge sort: pairs of runs of width w, src -> dst
                H_PAIR: begin
                    if (pair >= {1'b0, m}) st <= H_PASS;
                    else begin
                        a    <= pair[8:0];
                        aend <= (pair + {1'b0, w} > {1'b0, m}) ? m : 9'(pair + {1'b0, w});
                        b    <= (pair + {1'b0, w} > {1'b0, m}) ? m : 9'(pair + {1'b0, w});
                        bend <= (pair + {w, 1'b0} > {1'b0, m}) ? m : 9'(pair + {w, 1'b0});
                        o    <= pair[8:0];
                        pair <= pair + {w, 1'b0};
                        st   <= H_MERGE;
                    end
                end
                H_MERGE: begin
                    if (a < aend || b < bend) begin
                        if (take_a) a <= a + 9'd1; else b <= b + 9'd1;
                        o <= o + 9'd1;
                    end else st <= H_PAIR;
                end
                H_PASS: begin
                    ping <= !ping;
                    if ({w, 1'b0} >= {1'b0, m}) begin
                        i <= '0;
                        st <= H_COPY;
                    end else begin
                        w <= {w[7:0], 1'b0}; pair <= '0; st <= H_PAIR;
                    end
                end
                H_COPY: begin
                    i <= i + 9'd1;
                    root <= '0; leaf <= 10'd1;       // H_M0 adds K[0] and K[1]
                    if (i == m - 9'd1) st <= H_M0;
                end
                // Moffat-Katajainen, first phase: K[next] = sum of the two lightest
                H_M0: begin
                    root <= '0; leaf <= 10'd2; nxt <= 10'd1;
                    st <= (m == 9'd2) ? H_MD : H_MA;
                end
                H_MA: begin
                    if (leaf >= {1'b0, m} || kr < kl) begin t <= kr; root <= root + 10'd1; end
                    else begin t <= kl; leaf <= leaf + 10'd1; end
                    st <= H_MB;
                end
                H_MB: begin
                    if (leaf >= {1'b0, m} || (root < nxt && kr < kl)) begin
                        t <= t + kr; root <= root + 10'd1;
                    end else begin
                        t <= t + kl; leaf <= leaf + 10'd1;
                    end
                    st <= H_MC;
                end
                H_MC: begin
                    nxt <= nxt + 10'd1;
                    st  <= (nxt + 10'd1 == {1'b0, m} - 10'd1) ? H_MD : H_MA;
                end
                // second phase: parent pointers -> internal node depths
                H_MD: begin
                    nxt <= {1'b0, m} - 10'd3;
                    st  <= (m == 9'd2) ? H_MF : H_ME;
                end
                H_ME: begin
                    nxt <= nxt - 10'd1;
                    if (nxt == '0) st <= H_MF;
                end
                // third phase: leaf depths
                H_MF: begin
                    avbl <= 10'd1; used <= '0; dpth <= '0;
                    root <= {1'b0, m} - 10'd2; nxt <= {1'b0, m} - 10'd1;
                    st <= H_MG;
                end
                H_MG: begin
                    if (!root[9] && kr == KW'(dpth)) begin
                        used <= used + 10'd1; root <= root - 10'd1;
                    end else st <= H_MH;
                end
                H_MH: begin
                    if (avbl > used) begin
                        nxt <= nxt - 10'd1; avbl <= avbl - 10'd1;
                    end else begin
                        avbl <= {used[8:0], 1'b0}; dpth <= dpth + 10'd1; used <= '0;
                        if (used == '0) begin i <= '0; st <= H_CNT; end
                        else st <= H_MG;
                    end
                end
                // length counts (folded at maxlen), the Kraft total, the fix-up
                H_CNT: begin
                    num[kd] <= num[kd] + 10'd1;
                    i <= i + 9'd1;
                    if (i == m - 9'd1) begin j <= 5'd1; total <= '0; st <= H_TOT; end
                end
                H_TOT: begin
                    total <= total + (25'(num[j]) << (5'(maxlen) - j));
                    j <= j + 5'd1;
                    if (j == 5'(maxlen)) st <= H_E1;
                end
                H_E1: begin
                    if (total == (25'd1 << maxlen)) begin
                        j <= 5'(maxlen); i <= '0; st <= H_ASG;
                    end else begin
                        num[maxlen] <= num[maxlen] - 10'd1;
                        j <= 5'(maxlen) - 5'd1;
                        st <= H_E2;
                    end
                end
                H_E2: begin
                    if (num[j] != '0) begin
                        num[j] <= num[j] - 10'd1;
                        num[j + 5'd1] <= num[j + 5'd1] + 10'd2;
                        total <= total - 25'd1;
                        st <= H_E1;
                    end else j <= j - 5'd1;
                end
                // hand out the lengths, longest first, along the sorted order
                H_ASG: begin
                    if (j == '0) begin done <= 1'b1; st <= H_IDLE; end
                    else if (num[j] == '0) j <= j - 5'd1;
                    else begin
                        num[j] <= num[j] - 10'd1;
                        i <= i + 9'd1;
                    end
                end
                default: st <= H_IDLE;
            endcase
        end
    end
endmodule
