// DEFLATE block encoder and gzip framing: symbols from dfl_lz77 in, the .gz byte stream out.
// The model's split_blocks()/put_block()/gzip() exactly.
//
//   header   the 10 gzip header bytes
//   collect  symbols into the block buffer (SYMMAX x 24 bits, block RAM) while counting the
//            literal/length and distance codes; a match's distance is counted on the clock after
//            (one write port), so a match takes 2 clocks, a literal 1. The block ends after the
//            symbol that makes it SYMMAX symbols or RAWLIM raw bytes, or at the end marker; then
//            the match finder is held (hold) until the block is sent
//   trees    dfl_hufb builds the literal/length code, the distance code; the code lengths are
//            run-length coded (into a small buffer, counting the code-length symbols), and
//            dfl_hufb builds the code-length code
//   cost     exact bit counts of the block sent stored, with the fixed code and with the
//            dynamic codes; the smallest wins (stored < both, else dynamic < fixed, else fixed)
//   codes    canonical codes for the chosen lengths (the fixed ones, or the dynamic ones)
//   send     the block header, then: stored - LEN, NLEN and the raw bytes read back from the
//            match finder's history; dynamic - HLIT/HDIST/HCLEN, the code-length code, the
//            run-length coded lengths; then the symbols from the buffer and end-of-block
//   trailer  after the last block: pad to a byte, CRC-32 and the input length (little endian)
//
// The three codes share one table space (dfl_pkg T_LIT/T_DIST/T_CL) of counts, lengths and codes
// in distributed RAM. ~512 clocks to clear it per block, ~3k-6k to build the codes, ~340 for the
// costs, ~700 for the canonical codes, then about 2 clocks a symbol (3 a match) to send.
module dfl_block #(
    parameter int WB     = 15,
    parameter int SYMMAX = 8192,
    parameter int RAWLIM = 16384
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          start,     // a new stream: send the header, then take symbols
    output logic          busy,
    // symbols (dfl_lz77)
    input  logic          s_valid,
    output logic          s_ready,
    input  logic          s_lit,
    input  logic [7:0]    s_data,
    input  logic [14:0]   s_dist,
    input  logic          s_eof,
    output logic          hold,
    output logic          hold_now,  // hold, or the symbol being taken now ends the block
    input  logic          hold_ack,
    output logic [WB-1:0] h_addr,
    input  logic [7:0]    h_data,
    // for the trailer (final by the time the end marker arrives)
    input  logic [31:0]   crc,
    input  logic [31:0]   isize,
    // the .gz stream
    output logic          m_valid,
    input  logic          m_ready,
    output logic [7:0]    m_data,
    output logic          m_last,
    // counters: blocks sent stored / fixed / dynamic, deflate bits of the last block
    output logic [15:0]   n_stored,
    output logic [15:0]   n_fixed,
    output logic [15:0]   n_dyn
);
    import dfl_pkg::*;
    localparam int SB = $clog2(SYMMAX);
    localparam int FW = $clog2(SYMMAX + 2);
    localparam int CW = 24;              // bit costs

    typedef enum logic [5:0] {
        B_IDLE, B_HDR, B_CLR, B_COL, B_END, B_BLIT, B_BDIST, B_RLE, B_FL, B_BCL, B_HCL, B_COST,
        B_CHOOSE, B_CAN1, B_CAN2, B_CAN3, B_CANX, B_BHDR, B_SALIGN, B_SLEN, B_SRD, B_SPUT,
        B_DHDR, B_DCL, B_DRLE, B_RD, B_LD, B_P1, B_P2, B_EOB, B_NEXT, B_TALIGN, B_TCRC, B_TLEN,
        B_DONE
    } bst_t;
    bst_t st;

    // ---- tables (distributed RAM) -----------------------------------------------------------
    logic [FW-1:0] freq [512];
    logic [3:0]    lens [512];
    logic [14:0]   code [512];
    logic [8:0]    freq_a, len_ra, len_wa, code_ra, code_wa;
    logic          freq_we, len_we, code_we;
    logic [FW-1:0] freq_wd, freq_q;
    logic [3:0]    len_wd, len_q;
    logic [14:0]   code_wd, code_q;
    assign freq_q = freq[freq_a];
    assign len_q  = lens[len_ra];
    assign code_q = code[code_ra];
    always_ff @(posedge clk) begin
        if (freq_we) freq[freq_a] <= freq_wd;
        if (len_we)  lens[len_wa] <= len_wd;
        if (code_we) code[code_wa] <= code_wd;
    end

    // ---- block buffer --------------------------------------------------------------------------
    logic          sb_we;
    logic [SB-1:0] sb_wa, sb_ra;
    logic [23:0]   sb_q;
    dfl_ram #(.W (24), .DEPTH (SYMMAX)) u_sbuf (.clk, .we (sb_we), .waddr (sb_wa),
        .wdata ({s_lit, s_data, s_dist}), .raddr (sb_ra), .rdata (sb_q));

    // ---- run-length coded code lengths --------------------------------------------------------
    // written in B_FL at nr, read at i (its own LUT RAM: an array written inside the reset
    // process below would be built from flip-flops by Vivado)
    logic [8:0]    nr;
    logic [11:0]   rle_q;            // {symbol 5, extra 7} at i

    // ---- the Huffman builder ---------------------------------------------------------------------
    logic          hb_start, hb_done, hb_we;
    logic [8:0]    hb_base, hb_n, hb_fa, hb_la;
    logic [3:0]    hb_max, hb_len;
    dfl_hufb #(.FW (FW)) u_hufb (.clk, .rst_n, .start (hb_start), .base (hb_base), .n (hb_n),
        .maxlen (hb_max), .done (hb_done), .f_addr (hb_fa), .f_data (freq_q), .l_we (hb_we),
        .l_addr (hb_la), .l_len (hb_len));

    // ---- the bit packer ----------------------------------------------------------------------------
    logic        p_valid, p_ready, p_align, p_last, pk_empty;
    logic [31:0] p_bits;
    logic [5:0]  p_len;
    logic [2:0]  bitpos;
    dfl_bits u_bits (.clk, .rst_n, .p_valid, .p_ready, .p_bits, .p_len, .p_align, .p_last,
        .bitpos, .empty (pk_empty), .m_valid, .m_ready, .m_data, .m_last);

    // ---- state ----------------------------------------------------------------------------------
    logic [SB:0]   nsym;
    logic [16:0]   raw;
    logic [31:0]   bstart;
    logic [CW-1:0] extra, extra_cl, c_fix, c_dyn, c_sto;
    logic          last, dpend;
    logic [4:0]    dpend_c;
    logic [1:0]    kind;
    logic [9:0]    i;                // loop index
    logic [8:0]    hlit, hdist, mx;  // mx: highest symbol given a length (builder runs)
    logic [4:0]    hclen;
    logic [3:0]    cv;               // run-length coder: the run's value, its length
    logic [8:0]    rr;
    logic          nzf;
    logic [8:0]    can_base, can_n;
    logic          can_fix;
    logic [1:0]    can_tab;          // 0 lit, 1 dist, 2 cl
    logic [9:0]    bl [16];
    logic [14:0]   nc [16];
    logic [14:0]   cacc;
    logic [3:0]    cb;
    logic [SB:0]   k;
    logic [23:0]   cur;
    logic [3:0]    hi;               // header byte index
    logic [16:0]   si;               // stored block: raw bytes sent

    // the symbol coming in
    lcode_t sl;
    dcode_t sd;
    assign sl = len_code(s_data);
    assign sd = dist_code(s_dist);
    logic [16:0] raw_n;
    assign raw_n = raw + (s_lit ? 17'd1 : 17'(s_data) + 17'd3);
    logic take;
    assign take    = st == B_COL && s_valid && s_ready && !s_eof;
    assign s_ready = st == B_COL && !dpend;
    logic ends;                          // the symbol taken now ends the block
    assign ends     = nsym + 1'b1 == (SB+1)'(SYMMAX) || raw_n >= 17'(RAWLIM);
    assign hold_now = hold || (take && ends);

    // the symbol going out
    lcode_t ol;
    dcode_t od;
    assign ol = len_code(cur[22:15]);
    assign od = dist_code(cur[14:0]);

    // the run-length coder's next symbol (B_FL)
    logic [8:0] rk18, rk16;
    assign rk18 = rr > 9'd138 ? 9'd138 : rr;
    assign rk16 = rr > 9'd6 ? 9'd6 : rr;
    logic [4:0] fl_sym;
    logic [6:0] fl_ext;
    logic [8:0] fl_used;
    always_comb begin
        if (cv == '0) begin
            if (rr >= 9'd11)     begin fl_sym = 5'd18; fl_ext = 7'(rk18 - 9'd11); fl_used = rk18; end
            else if (rr >= 9'd3) begin fl_sym = 5'd17; fl_ext = 7'(rr - 9'd3);   fl_used = rr;   end
            else                 begin fl_sym = 5'd0;  fl_ext = '0;              fl_used = 9'd1; end
        end else if (!nzf)       begin fl_sym = 5'(cv); fl_ext = '0;            fl_used = 9'd1; end
        else if (rr >= 9'd3)     begin fl_sym = 5'd16; fl_ext = 7'(rk16 - 9'd3); fl_used = rk16; end
        else                     begin fl_sym = 5'(cv); fl_ext = '0;            fl_used = 9'd1; end
    end
    dfl_lram #(.W (12)) u_rle (.clk, .we (st == B_FL), .waddr (nr), .wdata ({fl_sym, fl_ext}),
        .raddr (i[8:0]), .rdata (rle_q));
    function automatic logic [2:0] cl_ebits(input logic [4:0] s);
        return s == 5'd18 ? 3'd7 : s == 5'd17 ? 3'd3 : s == 5'd16 ? 3'd2 : 3'd0;
    endfunction

    // the length the run-length coder reads (B_RLE): literal lengths, then distance lengths
    logic [9:0] rtot;
    assign rtot = {1'b0, hlit} + {1'b0, hdist};
    logic [8:0] rle_a;
    assign rle_a = (i < {1'b0, hlit}) ? i[8:0] : 9'(T_DIST) + 9'(i - {1'b0, hlit});

    // canonical codes: the length of entry i (the table's, or the fixed code's)
    logic [3:0] can_len;
    assign can_len = !can_fix ? len_q : (can_tab == 2'd1 ? 4'd5 : fixed_len(i[8:0]));
    function automatic logic [14:0] rev(input logic [14:0] c, input logic [3:0] n);
        logic [14:0] r;
        for (int b = 0; b < 15; b++) r[b] = c[14 - b];
        return r >> (4'd15 - n);
    endfunction

    // gzip header byte
    function automatic logic [7:0] hdr_byte(input logic [3:0] n);
        case (n)
            4'd0: return 8'h1F;  4'd1: return 8'h8B;  4'd2: return 8'h08;  4'd9: return 8'hFF;
            default: return 8'h00;
        endcase
    endfunction

    // stored-block bit count: 3, padding to a byte after the 3 header bits, LEN+NLEN, the bytes
    logic [2:0] pad;
    assign pad = 3'(8 - 4'((bitpos + 3'd3) & 3'd7)) & 3'd7;

    // ---- table addresses and writes per state -------------------------------------------------
    always_comb begin
        freq_a = hb_fa; freq_we = 1'b0; freq_wd = freq_q + 1'b1;
        len_ra = i[8:0]; len_we = 1'b0; len_wa = i[8:0]; len_wd = '0;
        code_ra = i[8:0]; code_we = 1'b0; code_wa = can_base + i[8:0];
        code_wd = rev(nc[can_len], can_len);
        sb_we = 1'b0; sb_wa = nsym[SB-1:0]; sb_ra = k[SB-1:0];
        h_addr = WB'(bstart + {15'd0, si});
        p_valid = 1'b0; p_bits = '0; p_len = '0; p_align = 1'b0; p_last = 1'b0;
        if (dpend) begin
            freq_a = 9'(T_DIST) + 9'(dpend_c); freq_we = 1'b1;
        end
        case (st)
            B_HDR: begin p_valid = 1'b1; p_bits = {24'd0, hdr_byte(hi)}; p_len = 6'd8; end
            B_CLR: begin
                freq_a = i[8:0]; freq_we = 1'b1; freq_wd = (i == 10'd256) ? FW'(1) : '0;
                len_we = 1'b1;
            end
            B_COL: if (take) begin
                sb_we = 1'b1;
                freq_a = s_lit ? {1'b0, s_data} : 9'd257 + 9'(sl.code);
                freq_we = 1'b1;
            end
            B_BLIT, B_BDIST, B_BCL: begin len_we = hb_we; len_wa = hb_la; len_wd = hb_len; end
            B_RLE: len_ra = rle_a;
            B_FL: begin freq_a = 9'(T_CL) + 9'(fl_sym); freq_we = 1'b1; end
            B_HCL: len_ra = 9'(T_CL) + 9'(cl_order(i[4:0]));
            B_COST: begin freq_a = i[8:0]; len_ra = i[8:0]; end
            B_CAN1, B_CAN3: len_ra = can_base + i[8:0];
            B_BHDR: begin p_valid = 1'b1; p_bits = {29'd0, kind, last}; p_len = 6'd3; end
            B_SALIGN, B_TALIGN: begin p_valid = 1'b1; p_align = 1'b1; end
            B_SLEN: begin p_valid = 1'b1; p_bits = {~raw[15:0], raw[15:0]}; p_len = 6'd32; end
            B_SPUT: begin
                p_valid = 1'b1; p_bits = {24'd0, h_data}; p_len = 6'd8;
                h_addr = WB'(bstart + {15'd0, si} + (p_ready ? 32'd1 : 32'd0));   // the next byte
            end
            B_DHDR: begin
                p_valid = 1'b1; p_len = 6'd14;
                p_bits = {18'd0, 4'(hclen - 5'd4), 5'(hdist - 9'd1), 5'(hlit - 9'd257)};
            end
            B_DCL: begin
                len_ra = 9'(T_CL) + 9'(cl_order(i[4:0]));
                p_valid = 1'b1; p_bits = {29'd0, len_q[2:0]}; p_len = 6'd3;
            end
            B_DRLE: begin
                len_ra = 9'(T_CL) + 9'(rle_q[11:7]); code_ra = len_ra;
                p_valid = 1'b1; p_len = 6'(len_q) + 6'(cl_ebits(rle_q[11:7]));
                p_bits = {17'd0, 15'(code_q)} | ({25'd0, rle_q[6:0]} << len_q);
            end
            B_P1: begin
                len_ra = cur[23] ? {1'b0, cur[22:15]} : 9'd257 + 9'(ol.code); code_ra = len_ra;
                p_valid = 1'b1;
                p_len = 6'(len_q) + (cur[23] ? 6'd0 : 6'(ol.nbits));
                p_bits = {17'd0, code_q} | (cur[23] ? 32'd0 : {27'd0, ol.value} << len_q);
            end
            B_P2: begin
                len_ra = 9'(T_DIST) + 9'(od.code); code_ra = len_ra;
                p_valid = 1'b1;
                p_len = 6'(len_q) + 6'(od.nbits);
                p_bits = {17'd0, code_q} | ({19'd0, od.value} << len_q);
            end
            B_EOB: begin
                len_ra = 9'd256; code_ra = 9'd256;
                p_valid = 1'b1; p_len = 6'(len_q); p_bits = {17'd0, code_q};
            end
            B_TCRC: begin p_valid = 1'b1; p_bits = crc; p_len = 6'd32; end
            B_TLEN: begin p_valid = 1'b1; p_bits = isize; p_len = 6'd32; p_last = 1'b1; end
            default: ;
        endcase
        code_we = st == B_CAN3 && can_len != '0;
        // the fixed code's lengths go into the length table too (the send states read it)
        if (st == B_CAN3 && can_fix) begin
            len_we = 1'b1; len_wa = can_base + i[8:0]; len_wd = can_len;
        end
    end

    assign busy = st != B_IDLE;

    logic [CW-1:0] fl_prod, fd_prod;     // count x length (B_COST)
    assign fl_prod = CW'(freq_q) * CW'(len_q);
    assign fd_prod = CW'(freq_q) * CW'(i < 10'd288 ? fixed_len(i[8:0]) : 4'd5);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= B_IDLE; hold <= 1'b0; nsym <= '0; raw <= '0; bstart <= '0; extra <= '0;
            extra_cl <= '0; c_fix <= '0; c_dyn <= '0; c_sto <= '0; last <= 1'b0; dpend <= 1'b0;
            dpend_c <= '0; kind <= '0; i <= '0; hlit <= '0; hdist <= '0; mx <= '0; hclen <= '0;
            cv <= '0; rr <= '0; nzf <= 1'b0; can_base <= '0; can_n <= '0; can_fix <= 1'b0;
            can_tab <= '0; cacc <= '0; cb <= '0; k <= '0; cur <= '0; hi <= '0; nr <= '0;
            si <= '0; hb_start <= 1'b0; hb_base <= '0; hb_n <= '0; hb_max <= '0;
            n_stored <= '0; n_fixed <= '0; n_dyn <= '0;
            for (int b = 0; b < 16; b++) begin bl[b] <= '0; nc[b] <= '0; end
        end else begin
            hb_start <= 1'b0;
            if (dpend) dpend <= 1'b0;
            if ((st == B_BLIT || st == B_BDIST || st == B_BCL) && hb_we && hb_len != '0 &&
                9'(hb_la - hb_base) > mx)
                mx <= 9'(hb_la - hb_base);
            case (st)
                B_IDLE: if (start) begin
                    hi <= '0; bstart <= '0; st <= B_HDR;
                end
                B_HDR: if (p_ready) begin
                    hi <= hi + 4'd1;
                    if (hi == 4'd9) begin i <= '0; st <= B_CLR; end
                end
                B_CLR: begin
                    i <= i + 10'd1;
                    if (i == 10'd511) begin
                        nsym <= '0; raw <= '0; extra <= '0; extra_cl <= '0; last <= 1'b0;
                        hold <= 1'b0; st <= B_COL;
                    end
                end
                B_COL: if (s_valid && s_ready) begin
                    if (s_eof) begin
                        last <= 1'b1; hold <= 1'b1; st <= B_END;
                    end else begin
                        nsym <= nsym + 1'b1;
                        raw  <= raw_n;
                        if (!s_lit) begin
                            dpend   <= 1'b1;
                            dpend_c <= sd.code;
                            extra   <= extra + CW'(sl.nbits) + CW'(sd.nbits);
                        end
                        if (ends) begin
                            hold <= 1'b1; st <= B_END;
                        end
                    end
                end
                B_END: if (hold_ack && !dpend) begin
                    hb_start <= 1'b1; hb_base <= 9'(T_LIT); hb_n <= 9'd286; hb_max <= 4'd15;
                    mx <= '0; st <= B_BLIT;
                end
                B_BLIT: if (hb_done) begin
                    hlit <= (mx + 9'd1 < 9'd257) ? 9'd257 : mx + 9'd1;
                    hb_start <= 1'b1; hb_base <= 9'(T_DIST); hb_n <= 9'd30; hb_max <= 4'd15;
                    mx <= '0; st <= B_BDIST;
                end
                B_BDIST: if (hb_done) begin
                    hdist <= mx + 9'd1;
                    i <= '0; rr <= '0; nr <= '0; st <= B_RLE;
                end
                // run-length code the lengths: runs are measured here, sent from B_FL
                B_RLE: begin
                    if (i == rtot) begin
                        if (rr != '0) st <= B_FL;
                        else begin
                            hb_start <= 1'b1; hb_base <= 9'(T_CL); hb_n <= 9'd19; hb_max <= 4'd7;
                            st <= B_BCL;
                        end
                    end else if (rr == '0) begin
                        cv <= len_q; rr <= 9'd1; nzf <= 1'b0; i <= i + 10'd1;
                    end else if (len_q == cv) begin
                        rr <= rr + 9'd1; i <= i + 10'd1;
                    end else st <= B_FL;
                end
                B_FL: begin
                    nr <= nr + 9'd1;
                    extra_cl <= extra_cl + CW'(cl_ebits(fl_sym));
                    if (cv != '0) nzf <= 1'b1;
                    rr <= rr - fl_used;
                    if (rr == fl_used) st <= B_RLE;
                end
                B_BCL: if (hb_done) begin i <= '0; hclen <= 5'd4; st <= B_HCL; end
                B_HCL: begin
                    if (len_q != '0 && 5'(i) + 5'd1 > hclen) hclen <= 5'(i) + 5'd1;
                    i <= i + 10'd1;
                    if (i == 10'd18) begin
                        i <= '0;
                        c_fix <= CW'(3) + extra;
                        c_dyn <= CW'(17) + extra + extra_cl;
                        st <= B_COST;
                    end
                end
                B_COST: begin
                    c_dyn <= c_dyn + fl_prod;
                    if (i < 10'd320) c_fix <= c_fix + fd_prod;
                    i <= i + 10'd1;
                    if (i == 10'd338) begin
                        c_dyn <= c_dyn + fl_prod + CW'(3) * CW'(hclen);
                        c_sto <= CW'(35) + CW'(pad) + {raw, 3'd0};
                        st <= B_CHOOSE;
                    end
                end
                B_CHOOSE: begin
                    if (c_sto < c_fix && c_sto < c_dyn) begin
                        kind <= 2'd0; n_stored <= n_stored + 16'd1; st <= B_BHDR;
                    end else begin
                        kind <= (c_dyn < c_fix) ? 2'd2 : 2'd1;
                        if (c_dyn < c_fix) n_dyn <= n_dyn + 16'd1; else n_fixed <= n_fixed + 16'd1;
                        can_fix <= !(c_dyn < c_fix);
                        can_tab <= 2'd0; can_base <= 9'(T_LIT); can_n <= 9'd288;
                        i <= '0; st <= B_CAN1;
                        for (int b = 0; b < 16; b++) bl[b] <= '0;
                    end
                end
                // canonical codes for one table: count the lengths, first codes, the codes
                B_CAN1: begin
                    bl[can_len] <= bl[can_len] + 10'd1;
                    i <= i + 10'd1;
                    if (i == {1'b0, can_n} - 10'd1) begin cb <= 4'd1; cacc <= '0; st <= B_CAN2; end
                end
                B_CAN2: begin
                    // code = (code + bl[b-1]) << 1 (b > 1), 0 for b = 1
                    nc[cb] <= (cb == 4'd1) ? 15'd0 : 15'((cacc + 15'(bl[cb - 4'd1])) << 1);
                    cacc   <= (cb == 4'd1) ? 15'd0 : 15'((cacc + 15'(bl[cb - 4'd1])) << 1);
                    cb <= cb + 4'd1;
                    if (cb == 4'd15) begin i <= '0; st <= B_CAN3; end
                end
                B_CAN3: begin
                    if (can_len != '0) nc[can_len] <= nc[can_len] + 15'd1;
                    i <= i + 10'd1;
                    if (i == {1'b0, can_n} - 10'd1) st <= B_CANX;
                end
                B_CANX: begin
                    for (int b = 0; b < 16; b++) bl[b] <= '0;
                    i <= '0;
                    if (can_tab == 2'd0) begin
                        can_tab <= 2'd1; can_base <= 9'(T_DIST); can_n <= 9'd30; st <= B_CAN1;
                    end else if (can_tab == 2'd1 && !can_fix) begin
                        can_tab <= 2'd2; can_base <= 9'(T_CL); can_n <= 9'd19; st <= B_CAN1;
                    end else st <= B_BHDR;
                end
                // send
                B_BHDR: if (p_ready) begin
                    i <= '0;
                    st <= kind == 2'd0 ? B_SALIGN : kind == 2'd2 ? B_DHDR : B_RD;
                    k <= '0;
                end
                B_SALIGN: if (p_ready) st <= B_SLEN;
                B_SLEN: if (p_ready) begin si <= '0; st <= (raw == '0) ? B_NEXT : B_SRD; end
                B_SRD: st <= B_SPUT;
                B_SPUT: if (p_ready) begin
                    si <= si + 17'd1;
                    if (si + 17'd1 == raw) st <= B_NEXT;
                end
                B_DHDR: if (p_ready) begin i <= '0; st <= B_DCL; end
                B_DCL: if (p_ready) begin
                    i <= i + 10'd1;
                    if (5'(i) + 5'd1 == hclen) begin i <= '0; st <= B_DRLE; end
                end
                B_DRLE: if (p_ready) begin
                    i <= i + 10'd1;
                    if (i[8:0] + 9'd1 == nr) st <= B_RD;
                end
                B_RD: st <= (nsym == '0) ? B_EOB : B_LD;
                B_LD: begin cur <= sb_q; k <= k + 1'b1; st <= B_P1; end
                B_P1: if (p_ready) st <= !cur[23] ? B_P2 : (k == nsym) ? B_EOB : B_LD;
                B_P2: if (p_ready) st <= (k == nsym) ? B_EOB : B_LD;
                B_EOB: if (p_ready) st <= B_NEXT;
                B_NEXT: begin
                    bstart <= bstart + {15'd0, raw};
                    i <= '0;
                    st <= last ? B_TALIGN : B_CLR;
                end
                B_TALIGN: if (p_ready) st <= B_TCRC;
                B_TCRC: if (p_ready) st <= B_TLEN;
                B_TLEN: if (p_ready) st <= B_DONE;
                B_DONE: if (pk_empty) begin hold <= 1'b0; st <= B_IDLE; end
                default: st <= B_IDLE;
            endcase
        end
    end
endmodule
