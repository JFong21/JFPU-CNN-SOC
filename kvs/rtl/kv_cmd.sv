// The protocol half of the key-value store: memcached's text commands, one request datagram at a
// time, exactly as kv_model.KVS.execute() runs them (same answers, same order of operations on
// the store, so the DDR2 contents match too).
//
// For each line of the datagram (kv_rx's request buffer, read a byte a clock, 1 clock latency):
//   1. tokenize: find the '\n' (none: the datagram ends there, as memcached would wait for more),
//      note the first 8 tokens (start, length), the token count, the command word, and the last
//      two tokens' first bytes (for "noreply" and "HTTP/"). A '\r' just before the '\n' is not
//      part of the line, and neither is anything from a NUL byte on (memcached reads the line as a
//      C string).
//   2. run the command: copy the key into the key buffer (for kv_store's compares) and the build
//      buffer (the new item's bytes, from offset 0 = item byte 32), hashing it with CRC-32 and
//      CRC-32C on the way; parse the numbers (C strtoull/strtol rules, see num_* below); call
//      kv_store's operations; build the new item's value in the build buffer (data from the
//      request, an old value read back for append/prepend, digits for incr/decr).
//   3. print the answer into the response buffer half (kv_tx), through small print programs
//      (strings from kv_rom_pkg, decimal numbers through a double-dabble converter, the key, the
//      value streamed from DDR2). A command whose output would pass RESP_SOFT is replaced by
//      "SERVER_ERROR out of memory ..." and the datagram stops there.
// At the end the response half goes to kv_tx (which cuts it into datagrams) and the request
// buffer slot is released.
module kv_cmd #(
    parameter int HB     = 20,
    parameter int PW     = 16,
    parameter int NPAGES = 112
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic [31:0]   now_s,
    input  logic          store_ready,
    // the request (kv_rx)
    input  logic          rq_full,
    input  logic [10:0]   rq_len,        // payload bytes after the 8-byte frame header
    output logic          rq_done,       // one clock: finished with it (and the response is committed)
    output logic [10:0]   rq_raddr,
    input  logic [7:0]    rq_rdata,      // byte rq_raddr of the clock before
    // the response (kv_tx)
    input  logic          rs_free,       // the half we write next is free
    output logic          rs_we,
    output logic [13:0]   rs_waddr,
    output logic [7:0]    rs_wdata,
    output logic          rs_commit,     // one clock, with rs_len: the half is ready to send
    output logic [13:0]   rs_len,
    // kv_store
    output logic          op_v,
    output kv_pkg::op_t   op,
    input  logic          st_done,
    output logic [7:0]    klen,
    output logic [31:0]   ha,
    output logic [31:0]   hb,
    input  logic [3:0]    kb_row,
    output logic [127:0]  kb_q,
    output logic [11:0]   size,
    output logic [22:0]   protect,
    output logic [22:0]   addr,
    output logic [31:0]   w_exptime,
    output logic [31:0]   w_flags,
    output logic [63:0]   w_cas,
    output logic [15:0]   w_vlen,
    output logic [7:0]    w_ref,
    input  logic [6:0]    bb_row,
    output logic [127:0]  bb_q,
    output logic [63:0]   flush_cas,
    input  logic          hit,
    input  logic          oom,
    input  logic [22:0]   it_addr,
    input  logic [22:0]   alloc_addr,
    input  logic [31:0]   it_exptime,
    input  logic [31:0]   it_flags,
    input  logic [63:0]   it_cas,
    input  logic [15:0]   it_vlen,
    input  logic [7:0]    it_ref,
    input  logic          val_v,
    input  logic [7:0]    val_d,
    output logic          val_rdy,
    // counters: one clock per event (kv_pkg::ctr_t numbering), and their values for "stats"
    output logic [kv_pkg::NCTR-1:0]        ev,
    input  logic [kv_pkg::NCTR-1:0][31:0]  ctr,
    input  logic [7:0]                     pages_used,
    output logic                           idle         // between requests
);
    import kv_pkg::*;
    import kv_rom_pkg::*;

    // ---- small helpers ------------------------------------------------------------------------
    function automatic logic [31:0] crc_step(input logic [31:0] c, input logic [7:0] d,
                                             input logic [31:0] poly);
        c = c ^ {24'd0, d};
        for (int i = 0; i < 8; i++) c = c[0] ? (c >> 1) ^ poly : (c >> 1);
        return c;
    endfunction
    function automatic logic is_ws(input logic [7:0] b);
        return b == 8'h20 || (b >= 8'h09 && b <= 8'h0D);
    endfunction

    // ---- buffers --------------------------------------------------------------------------------
    // key buffer: 16 rows x 16 bytes, written a byte at a time, read a row at a time (async)
    logic [127:0] kbm [16];
    logic         kb_we;
    logic [7:0]   kb_wa, kb_wd;
    always_ff @(posedge clk)
        if (kb_we)
            for (int l = 0; l < 16; l++)
                if (kb_wa[3:0] == 4'(l)) kbm[kb_wa[7:4]][8*l +: 8] <= kb_wd;
    assign kb_q = kbm[kb_row];
    // build buffer: 128 rows x 16 bytes (block RAM with byte enables), registered row read
    logic [127:0] bbm [128];
    logic         bb_we;
    logic [10:0]  bb_wa;
    logic [7:0]   bb_wd;
    always_ff @(posedge clk) begin
        if (bb_we)
            for (int l = 0; l < 16; l++)
                if (bb_wa[3:0] == 4'(l)) bbm[bb_wa[10:4]][8*l +: 8] <= bb_wd;
        bb_q <= bbm[bb_row];
    end

    // ---- state ----------------------------------------------------------------------------------
    typedef enum logic [6:0] {
        C_WAIT, C_IDLE, C_LINE, C_TW, C_TOK, C_DISP, C_NEXT, C_FIN, C_FIN2, C_ERRSTR, C_VERB,
        C_OVF, C_OVF2,
        // calls
        C_OP, C_OPW, K_W, K_RUN, N_W, N_RUN, D_W, D_RUN, F_RUN, V_RUN,
        R1_W, R1_RD,
        // printer
        P_NEXT, P_STR, P_CONV, P_DIG, P_KEY, P_VAL,
        // get family
        G_START, G_GATX, G_SCAN, G_SW, G_SRUN, G_LOOK, G_HIT, G_EXP, G_REF, G_VAL, G_END, G_LONG,
        // set/add/replace/append/prepend/cas
        U_START, U_FLAGS, U_EXP, U_VLEN, U_CAS, U_SIZE, U_LARGE, U_LDEL, U_LDEL2, U_ALLOC, U_ALLOCD,
        U_DCHK, U_DCHK2, U_DCHK3, U_KILLX, U_COPY, U_LOOK, U_DEC, U_APP, U_APPA, U_APPB, U_APPC,
        U_WRITE, U_LINK, U_RESP,
        // incr/decr
        A_START, A_DELTA, A_LOOK, A_VAL, A_VALD, A_CONV, A_CONVD, A_FILL, A_WRITE, A_ALLOC, A_NEW,
        A_NEWW, A_LINK, A_RESP,
        // delete, touch, flush_all
        X_START, X_ZERO, X_ZERO2, X_KEY, X_LOOK, X_DEL, T_START, T_EXP, T_LOOK, T_SET, T_REF,
        F_START, F_NUM
    } st_t;
    st_t st, ret, pret, cret;
    assign idle = st == C_IDLE;

    // the request: position, read address (rq_raddr) and the address of rq_rdata
    logic [10:0] plen, pos, ra, ra_q, ls, le, ce;
    assign rq_raddr = ra;
    always_ff @(posedge clk) ra_q <= ra;

    // tokens
    logic [4:0]  tcnt;
    logic [10:0] ts [8];
    logic [10:0] tl [8];
    logic        topen, prev_cr;
    logic        nul;                            // a NUL byte seen in this line (memcached: the line ends there)
    logic [10:0] nulp;                           // ... where
    logic [79:0] t0c;                            // the command word's first 10 bytes
    logic [10:0] t0l;
    logic [10:0] lts, ltl, pts, ptl;             // last and previous token
    logic [63:0] ltc, ptc;                       // ... their first 8 bytes
    logic [4:0]  nt;                             // memcached's ntokens (tokens + 1)

    // the response
    logic        wh;                             // the half being written
    logic [12:0] wp, cmd_start, run;
    logic        ovf, force_w, is_get_cmd;

    // command decode
    typedef enum logic [4:0] {
        K_GET, K_GETS, K_GAT, K_GATS, K_SET, K_ADD, K_REPLACE, K_APPEND, K_PREPEND, K_CAS,
        K_INCR, K_DECR, K_DELETE, K_TOUCH, K_FLUSH, K_VERSION, K_VERBOSITY, K_STATS, K_QUIT, K_OTHER
    } cmd_t;
    cmd_t cmd;
    // s: the word as a string literal (first letter in the high byte), n: its length
    function automatic logic w_is(input logic [79:0] c, input logic [10:0] l, input logic [79:0] s,
                                  input int n);
        logic ok;
        ok = l == 11'(n);
        for (int i = 0; i < 10; i++) if (i < n && c[8*i +: 8] != s[8*(n-1-i) +: 8]) ok = 1'b0;
        return ok;
    endfunction
    always_comb begin
        cmd = K_OTHER;
        if (w_is(t0c, t0l, "get", 3))            cmd = K_GET;
        else if (w_is(t0c, t0l, "gets", 4))      cmd = K_GETS;
        else if (w_is(t0c, t0l, "gat", 3))       cmd = K_GAT;
        else if (w_is(t0c, t0l, "gats", 4))      cmd = K_GATS;
        else if (w_is(t0c, t0l, "set", 3))       cmd = K_SET;
        else if (w_is(t0c, t0l, "add", 3))       cmd = K_ADD;
        else if (w_is(t0c, t0l, "replace", 7))   cmd = K_REPLACE;
        else if (w_is(t0c, t0l, "append", 6))    cmd = K_APPEND;
        else if (w_is(t0c, t0l, "prepend", 7))   cmd = K_PREPEND;
        else if (w_is(t0c, t0l, "cas", 3))       cmd = K_CAS;
        else if (w_is(t0c, t0l, "incr", 4))      cmd = K_INCR;
        else if (w_is(t0c, t0l, "decr", 4))      cmd = K_DECR;
        else if (w_is(t0c, t0l, "delete", 6))    cmd = K_DELETE;
        else if (w_is(t0c, t0l, "touch", 5))     cmd = K_TOUCH;
        else if (w_is(t0c, t0l, "flush_all", 9)) cmd = K_FLUSH;
        else if (w_is(t0c, t0l, "version", 7))   cmd = K_VERSION;
        else if (w_is(t0c, t0l, "verbosity", 9)) cmd = K_VERBOSITY;
        else if (w_is(t0c, t0l, "stats", 5))     cmd = K_STATS;
        else if (w_is(t0c, t0l, "quit", 4))      cmd = K_QUIT;
    end
    cmd_t c_q;                                   // the command being run
    logic last_noreply, last_http, noreply;
    assign last_noreply = ltl == 11'd7 && ltc[55:0] == {"ylperon"};
    assign last_http    = ltl >= 11'd5 && ltc[39:0] == {"/PTTH"};

    // ---- numbers --------------------------------------------------------------------------------
    // C strtoull/strtol as memcached's safe_strto* use them: leading whitespace, a sign, digits,
    // then the end or whitespace. num_kind: 0 strtoull, 1 strtoul (32-bit result), 2 strtol -> int32
    logic [2:0]  np;                             // 0 leading ws, 1 sign seen, 2 digits, 3 stopped, 4 bad
    logic        nneg, novf;
    logic [63:0] nmag;
    logic [1:0]  nkind;
    logic [10:0] ns, nl;
    logic [63:0] nval;
    logic        nok;
    function automatic logic [67:0] mul10_add(input logic [63:0] m, input logic [3:0] d);
        return {4'd0, m} * 68'd10 + 68'(d);
    endfunction
    logic [67:0] nnext;
    logic [7:0]  nb;                             // the byte the parser takes this clock
    assign nnext = mul10_add(nmag, nb[3:0]);
    // the parser's verdict at the end of the input
    logic        n_end_ok;
    logic [63:0] n_end_v;
    always_comb begin
        logic [63:0] v;
        v = nneg ? -nmag : nmag;
        n_end_ok = (np == 3'd2 || np == 3'd3) && !novf;
        case (nkind)
            2'd0, 2'd1: if (nneg && v[63]) n_end_ok = 1'b0;
            default:    if (nneg ? nmag > 64'h8000_0000_0000_0000 : nmag[63]) n_end_ok = 1'b0;
        endcase
        n_end_v = nkind == 2'd0 ? v : {32'd0, v[31:0]};
    end
    logic n_take;                                // the parser takes nb this clock

    // ---- decimal output: double dabble --------------------------------------------------------------
    logic [79:0] bcd;
    logic [63:0] dbin;
    logic [6:0]  dcnt, dwid;                   // bits converted so far / to convert
    logic [4:0]  dlen;                           // significant digits in bcd
    always_comb begin
        dlen = 5'd1;
        for (int i = 1; i < 20; i++) if (bcd[4*i +: 4] != 4'd0) dlen = 5'(i + 1);
    end
    // one double-dabble step: add 3 to every digit >= 5, shift left, bring in `in`
    function automatic logic [79:0] dabble(input logic [79:0] b, input logic in);
        for (int i = 0; i < 20; i++) if (b[4*i +: 4] >= 4'd5) b[4*i +: 4] = b[4*i +: 4] + 4'd3;
        return {b[78:0], in};
    endfunction

    // ---- the item being worked on -----------------------------------------------------------------
    logic [31:0] crca, crcb;
    logic [8:0]  kcnt;                           // key bytes copied (get scan: up to 251)
    logic [10:0] ks, kp;
    logic [31:0] u_flags, u_exp, e_rt;
    logic [31:0] u_vlen;
    logic [63:0] u_cas, cas_ctr, delta, aval;
    logic        u_ok;
    logic [5:0]  u_resp;
    logic [10:0] ds;                             // the data block's first byte
    logic [11:0] dend;                           // ... and the byte after its "\r\n"
    logic        have_slot;
    logic [22:0] slot;
    logic [10:0] cp_src, cp_n, cp_dst;           // copies into the build buffer
    logic [10:0] cp_i;
    logic [15:0] fill_n;
    logic        flush_pend;
    logic [31:0] flush_at;
    logic [7:0]  rbyte;
    logic [63:0] fcas;
    logic        a_started;
    logic [10:0] klen11;
    assign ha = ~crca;
    assign hb = ~crcb;
    assign flush_cas = fcas;
    assign klen11 = {3'd0, klen};

    // memcached's mc_realtime() (boot_unix = 0)
    function automatic logic [31:0] mc_realtime(input logic [31:0] e, input logic [31:0] now);
        if (e == 32'd0) return 32'd0;
        if (e[31]) return 32'd1;
        if (e <= 32'(REALTIME_MAXDELTA)) return now + e;
        return e;
    endfunction

    // ---- the printer --------------------------------------------------------------------------------
    typedef enum logic [1:0] { PG_STR, PG_VALUE, PG_STATS, PG_DIG } prog_t;
    prog_t       prog;
    logic [4:0]  pstep;
    logic [5:0]  pstr, ps_id;
    logic [6:0]  ps_i;                           // byte of the string
    logic [4:0]  si;
    logic [1:0]  sk;
    logic        with_cas;
    logic [4:0]  dg_i;
    logic [8:0]  pk_i;
    // stats values
    function automatic logic [31:0] stat_val(input logic [4:0] i, input logic [31:0] now,
                                             input logic [NCTR-1:0][31:0] c, input logic [7:0] pu);
        if (i == 5'd0) return now - 32'd2;                       // uptime
        if (i == 5'd1) return now;                               // time
        if (i >= 5'd2 && i <= 5'd25) return c[i - 5'd2];         // the counters up to conflict_evictions
        if (i == 5'd26) return {24'd0, pu};                      // pages_used
        if (i == 5'd27) return 32'(NPAGES) << (PW + 4);          // limit_maxbytes
        return c[C_RX_DROPPED];
    endfunction

    // print item decode
    typedef enum logic [2:0] { I_STR, I_NUM, I_KEY, I_VAL, I_DIG, I_END, I_SKIP } it_t;
    it_t         ity;
    logic [5:0]  istr;
    logic [63:0] inum;
    logic [6:0]  iw;
    always_comb begin
        ity = I_END; istr = S_ERROR; inum = '0; iw = 7'd32;
        case (prog)
            PG_STR: if (pstep == 0) begin ity = I_STR; istr = pstr; end
            PG_DIG: if (pstep == 0) ity = I_DIG; else if (pstep == 1) begin ity = I_STR; istr = S_CRLF; end
            PG_VALUE: case (pstep)
                5'd0:  begin ity = I_STR; istr = S_VALUE; end
                5'd1:  ity = I_KEY;
                5'd2:  begin ity = I_STR; istr = S_SP; end
                5'd3:  begin ity = I_NUM; inum = {32'd0, it_flags}; iw = 7'd32; end
                5'd4:  begin ity = I_STR; istr = S_SP; end
                5'd5:  begin ity = I_NUM; inum = {48'd0, it_vlen}; iw = 7'd16; end
                5'd6:  begin ity = with_cas ? I_STR : I_SKIP; istr = S_SP; end
                5'd7:  begin ity = with_cas ? I_NUM : I_SKIP; inum = it_cas; iw = 7'd64; end
                5'd8:  begin ity = I_STR; istr = S_CRLF; end
                5'd9:  ity = I_VAL;
                5'd10: begin ity = I_STR; istr = S_CRLF; end
                default: ity = I_END;
            endcase
            PG_STATS: begin
                if (si == 5'(NSTAT)) begin
                    if (sk == 0) begin ity = I_STR; istr = S_END; end
                end else case (sk)
                    2'd0: begin ity = I_STR; istr = 6'(S_ST_UPTIME) + 6'(si); end
                    2'd1: begin ity = I_NUM; inum = {32'd0, stat_val(si, now_s, ctr, pages_used)}; iw = 7'd32; end
                    2'd2: begin ity = I_STR; istr = S_CRLF; end
                    default: begin ity = si == 5'd1 ? I_STR : I_SKIP; istr = S_STAT_VER; end
                endcase
            end
            default: ;
        endcase
    end

    // what goes into the response this clock
    logic       em_v;
    logic [7:0] em_d;
    always_comb begin
        em_v = 1'b0; em_d = 8'h00;
        case (st)
            P_STR: begin em_v = 1'b1; em_d = rom(str_off(ps_id) + ROM_AW'(ps_i)); end
            P_DIG: begin em_v = 1'b1; em_d = 8'h30 + 8'(bcd[4*(dlen - 5'd1 - dg_i) +: 4]); end
            P_KEY: begin em_v = 1'b1; em_d = kbm[pk_i[7:4]][8*pk_i[3:0] +: 8]; end
            P_VAL: begin em_v = val_v; em_d = val_d; end
            default: ;
        endcase
    end
    logic em_room;
    assign em_room  = force_w || wp < 13'(RESP_SOFT);
    assign rs_we    = em_v && em_room && !ovf;
    assign rs_waddr = {wh, wp};
    assign rs_wdata = em_d;

    // counters
    logic [NCTR-1:0] evq;
    assign ev = evq;

    // the byte the number parser sees: from the request (tokens) or the value stream (incr)
    assign nb     = st == A_VAL ? val_d : rq_rdata;
    assign n_take = (st == N_RUN && ra_q - ns < nl) || (st == A_VAL && val_v);
    assign val_rdy = st == P_VAL || st == V_RUN || st == A_VAL;

    // key byte being copied (K_RUN: a token; G_SRUN: a get key)
    logic       kc_take;
    logic [7:0] kc_i;
    assign kc_take = st == K_RUN ||
                     (st == G_SRUN && ra_q < ce && rq_rdata != 8'h20 && kcnt <= 9'd250);
    assign kc_i   = kcnt[7:0];
    always_comb begin
        kb_we = 1'b0; kb_wa = kc_i; kb_wd = rq_rdata;
        bb_we = 1'b0; bb_wa = 11'(kc_i); bb_wd = rq_rdata;
        if (kc_take) begin kb_we = 1'b1; bb_we = 1'b1; end
        case (st)
            D_RUN: if (cp_i < cp_n) begin bb_we = 1'b1; bb_wa = cp_dst + cp_i; bb_wd = rq_rdata; end
            V_RUN: if (val_v) begin bb_we = 1'b1; bb_wa = cp_dst + cp_i; bb_wd = val_d; end
            F_RUN: begin
                bb_we = 1'b1; bb_wa = cp_dst + cp_i;
                bb_wd = cp_i < 11'(dlen) ? 8'h30 + 8'(bcd[4*(dlen - 5'd1 - cp_i[4:0]) +: 4]) : 8'h20;
            end
            default: ;
        endcase
    end

    // ---- the state machine ----------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= C_WAIT; ret <= C_IDLE; pret <= C_IDLE; cret <= C_IDLE;
            plen <= '0; pos <= '0; ra <= '0; ls <= '0; le <= '0; ce <= '0;
            tcnt <= '0; topen <= 1'b0; prev_cr <= 1'b0; t0c <= '0; t0l <= '0; nul <= 1'b0; nulp <= '0;
            lts <= '0; ltl <= '0; pts <= '0; ptl <= '0; ltc <= '0; ptc <= '0; nt <= '0;
            for (int i = 0; i < 8; i++) begin ts[i] <= '0; tl[i] <= '0; end
            wh <= 1'b0; wp <= '0; cmd_start <= '0; run <= '0; ovf <= 1'b0; force_w <= 1'b0;
            is_get_cmd <= 1'b0; c_q <= K_OTHER; noreply <= 1'b0;
            np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0; nkind <= '0; ns <= '0; nl <= '0;
            nval <= '0; nok <= 1'b0;
            bcd <= '0; dbin <= '0; dcnt <= '0; dwid <= '0;
            crca <= '1; crcb <= '1; kcnt <= '0; ks <= '0; kp <= '0; klen <= '0;
            u_flags <= '0; u_exp <= '0; e_rt <= '0; u_vlen <= '0; u_cas <= '0; cas_ctr <= '0;
            delta <= '0; aval <= '0; u_ok <= 1'b0; u_resp <= '0; ds <= '0; dend <= '0;
            have_slot <= 1'b0; slot <= '0; cp_src <= '0; cp_n <= '0; cp_dst <= '0; cp_i <= '0;
            fill_n <= '0; flush_pend <= 1'b0; flush_at <= '0; fcas <= '0; rbyte <= '0;
            prog <= PG_STR; pstep <= '0; pstr <= '0; ps_id <= '0; ps_i <= '0; si <= '0; sk <= '0;
            with_cas <= 1'b0; dg_i <= '0; pk_i <= '0;
            op_v <= 1'b0; op <= OP_LOOKUP; size <= '0; protect <= '0; addr <= '0;
            w_exptime <= '0; w_flags <= '0; w_cas <= '0; w_vlen <= '0; w_ref <= '0;
            rq_done <= 1'b0; rs_commit <= 1'b0; rs_len <= '0; evq <= '0;
        end else begin
            op_v <= 1'b0;
            rq_done <= 1'b0;
            rs_commit <= 1'b0;
            evq <= '0;
            // the response pointer
            if (em_v && !ovf) begin
                if (em_room) wp <= wp + 1'b1;
                else         ovf <= 1'b1;
            end
            // the number parser
            if (n_take) begin
                case (np)
                    3'd0: if (is_ws(nb)) ;
                          else if (nb == "+" || nb == "-") begin nneg <= nb == "-"; np <= 3'd1; end
                          else if (nb >= "0" && nb <= "9") begin
                              np <= 3'd2; nmag <= {60'd0, nb[3:0]};
                          end else np <= 3'd4;
                    3'd1, 3'd2: if (nb >= "0" && nb <= "9") begin
                              np <= 3'd2;
                              if (!novf) begin
                                  if (nnext[67:64] != 4'd0) novf <= 1'b1;
                                  else nmag <= nnext[63:0];
                              end
                          end else if (np == 3'd2 && (is_ws(nb) || nb == 8'h00)) np <= 3'd3;   // (NUL: a C string ends)
                          else np <= 3'd4;
                    default: ;
                endcase
            end
            // a key byte
            if (kc_take) begin
                if (kcnt <= 9'd250) begin
                    crca <= crc_step(crca, rq_rdata, 32'hEDB8_8320);
                    crcb <= crc_step(crcb, rq_rdata, 32'h82F6_3B78);
                end
                kcnt <= kcnt + 1'b1;
            end

            case (st)
                C_WAIT: if (store_ready) st <= C_IDLE;
                // ---- a datagram ------------------------------------------------------------------
                C_IDLE: if (rq_full && rs_free) begin
                    plen <= rq_len; pos <= '0; wp <= '0; run <= '0; ovf <= 1'b0; force_w <= 1'b0;
                    st <= C_LINE;
                end
                C_LINE: begin
                    if (flush_pend && now_s >= flush_at && pos < plen) begin
                        fcas <= cas_ctr + 64'd1;
                        flush_pend <= 1'b0;
                    end
                    if (pos >= plen) st <= C_FIN;
                    else begin
                        cmd_start <= wp; ls <= pos;
                        tcnt <= '0; topen <= 1'b0; prev_cr <= 1'b0; t0l <= '0; nul <= 1'b0;
                        ltl <= '0; ptl <= '0;
                        ra <= pos; st <= C_TW;
                    end
                end
                C_TW: begin ra <= ra + 1'b1; st <= C_TOK; end
                C_TOK: begin                     // byte ra_q = rq_rdata
                    ra <= ra + 1'b1;
                    if (ra_q >= plen) st <= C_FIN;           // no '\n': memcached waits; we stop
                    else if (rq_rdata == 8'h0A) begin
                        le <= ra_q;
                        ce <= nul ? nulp : prev_cr ? ra_q - 11'd1 : ra_q;
                        if (prev_cr && topen) begin
                            // the '\r' belongs to the last token: drop it (and the token, if that
                            // was all of it)
                            if (ltl == 11'd1) begin
                                tcnt <= tcnt - 1'b1;
                                lts <= pts; ltl <= ptl; ltc <= ptc;
                                if (tcnt == 5'd1) t0l <= '0;
                            end else begin
                                ltl <= ltl - 1'b1;
                                if (tcnt <= 5'd8) tl[3'(tcnt - 1'b1)] <= tl[3'(tcnt - 1'b1)] - 1'b1;
                                if (tcnt == 5'd1) t0l <= t0l - 1'b1;
                            end
                        end
                        st <= C_DISP;
                    end else if (nul) begin
                        // past a NUL: memcached reads the line with strlen(), so nothing here counts
                    end else if (rq_rdata == 8'h00) begin
                        nul <= 1'b1; nulp <= ra_q; topen <= 1'b0; prev_cr <= 1'b0;
                    end else begin
                        prev_cr <= rq_rdata == 8'h0D;
                        if (rq_rdata == 8'h20) topen <= 1'b0;
                        else if (!topen) begin       // a new token
                            topen <= 1'b1;
                            if (tcnt != 5'd30) tcnt <= tcnt + 1'b1;
                            if (tcnt < 5'd8) begin ts[tcnt[2:0]] <= ra_q; tl[tcnt[2:0]] <= 11'd1; end
                            if (tcnt == 5'd0) begin t0c <= {72'd0, rq_rdata}; t0l <= 11'd1; end
                            pts <= lts; ptl <= ltl; ptc <= ltc;
                            lts <= ra_q; ltl <= 11'd1; ltc <= {56'd0, rq_rdata};
                        end else begin
                            if (tcnt <= 5'd8) tl[3'(tcnt - 1'b1)] <= tl[3'(tcnt - 1'b1)] + 1'b1;
                            if (tcnt == 5'd1) begin
                                if (t0l < 11'd10) t0c[8*t0l[3:0] +: 8] <= rq_rdata;
                                t0l <= t0l + 1'b1;
                            end
                            if (ltl < 11'd8) ltc[8*ltl[2:0] +: 8] <= rq_rdata;
                            ltl <= ltl + 1'b1;
                        end
                    end
                end
                C_DISP: begin
                    nt <= tcnt + 1'b1;
                    c_q <= cmd;
                    is_get_cmd <= cmd == K_GET || cmd == K_GETS || cmd == K_GAT || cmd == K_GATS;
                    pos <= le + 1'b1;
                    case (cmd)
                        K_GET, K_GETS, K_GAT, K_GATS: st <= G_START;
                        K_SET, K_ADD, K_REPLACE, K_APPEND, K_PREPEND, K_CAS: st <= U_START;
                        K_INCR, K_DECR: st <= A_START;
                        K_DELETE: st <= X_START;
                        K_TOUCH: st <= T_START;
                        K_FLUSH: st <= F_START;
                        K_VERSION: begin pstr <= S_VERSION; st <= C_ERRSTR; end
                        K_VERBOSITY: begin
                            if (tcnt != 5'd2 && tcnt != 5'd3) begin pstr <= S_ERROR; st <= C_ERRSTR; end
                            else begin           // the level must be a number (safe_strtoul)
                                noreply <= last_noreply;
                                ns <= ts[1]; nl <= tl[1]; nkind <= 2'd1; np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0;
                                ra <= ts[1]; cret <= C_VERB; st <= N_W;
                            end
                        end
                        K_STATS: begin
                            if (tcnt == 5'd1) begin
                                prog <= PG_STATS; pstep <= '0; si <= '0; sk <= '0; pret <= C_NEXT; st <= P_NEXT;
                            end else begin pstr <= S_ERROR; st <= C_ERRSTR; end
                        end
                        K_QUIT: st <= C_FIN;
                        default: begin
                            if (tcnt != 0 && last_http) st <= C_FIN;
                            else begin pstr <= S_ERROR; st <= C_ERRSTR; end
                        end
                    endcase
                end
                C_VERB: begin pstr <= nok ? S_OK : S_E_FMT; st <= noreply ? C_NEXT : C_ERRSTR; end
                // print the string pstr, then on to the next command
                C_ERRSTR: begin prog <= PG_STR; pstep <= '0; pret <= C_NEXT; st <= P_NEXT; end
                C_NEXT: begin                    // the command printed (or not); was it too much?
                    if (ovf) st <= C_OVF;
                    else begin
                        if (is_get_cmd && !(u_resp == 6'(S_E_FMT))) run <= wp;
                        st <= C_LINE;
                    end
                end
                C_OVF: begin                     // too much output: the error in its place, stop
                    wp <= cmd_start; ovf <= 1'b0; force_w <= 1'b1;
                    pstr <= is_get_cmd ? S_E_OOM_GET : S_E_OOM;
                    prog <= PG_STR; pstep <= '0; pret <= C_OVF2; st <= P_NEXT;
                end
                C_OVF2: st <= C_FIN;
                C_FIN: begin                     // hand the response over, release the request
                    if (wp != 0) begin
                        rs_commit <= 1'b1; rs_len <= {1'b0, wp};
                        wh <= !wh;
                    end
                    rq_done <= 1'b1;
                    st <= C_FIN2;
                end
                C_FIN2: st <= C_IDLE;

                // ---- calls ---------------------------------------------------------------------------
                // a kv_store operation (op set by the caller), back to cret
                C_OP:  begin op_v <= 1'b1; st <= C_OPW; end
                C_OPW: if (st_done) st <= cret;
                // copy the key token (ks, klen) into the key and build buffers, hashing it
                K_W:   begin ra <= ra + 1'b1; st <= K_RUN; end
                K_RUN: begin
                    ra <= ra + 1'b1;
                    if (ra_q - ks + 11'd1 >= klen11) st <= cret;
                end
                // parse the number token (ns, nl), back to cret with nok/nval
                N_W:   begin ra <= ra + 1'b1; st <= N_RUN; end
                N_RUN: begin
                    ra <= ra + 1'b1;
                    if (ra_q - ns + 11'd1 >= nl) st <= R1_RD;     // (R1_RD also latches the verdict)
                end
                // copy cp_n request bytes from cp_src to build buffer byte cp_dst
                D_W:   begin ra <= ra + 1'b1; cp_i <= '0; st <= cp_n == 0 ? cret : D_RUN; end
                D_RUN: begin
                    ra <= ra + 1'b1;
                    cp_i <= cp_i + 1'b1;
                    if (cp_i + 1'b1 >= cp_n) st <= cret;
                end
                // the value (RDVAL already asked for) into the build buffer at cp_dst
                V_RUN: begin
                    if (val_v) cp_i <= cp_i + 1'b1;
                    if (st_done) st <= cret;
                end
                // the digits in bcd and spaces, fill_n bytes, into the build buffer at cp_dst
                F_RUN: begin
                    cp_i <= cp_i + 1'b1;
                    if (16'(cp_i) + 16'd1 >= fill_n) st <= cret;
                end
                // read one request byte (ra set by the caller) into rbyte
                R1_W:  st <= R1_RD;
                R1_RD: begin
                    rbyte <= rq_rdata;
                    nok <= n_end_ok; nval <= n_end_v;
                    st <= cret;
                end

                // ---- the printer: run program `prog` from pstep, back to pret ---------------------
                P_NEXT: begin
                    if (ovf) st <= pret;
                    else case (ity)
                        I_STR: begin ps_id <= istr; ps_i <= '0; st <= P_STR; end
                        I_NUM: begin
                            bcd <= '0; dcnt <= '0; dwid <= iw;
                            dbin <= iw == 7'd16 ? {inum[15:0], 48'd0} : iw == 7'd32 ? {inum[31:0], 32'd0} : inum;
                            st <= P_CONV;
                        end
                        I_KEY: begin pk_i <= '0; st <= klen == 0 ? P_NEXT : P_KEY; end
                        I_VAL: begin op <= OP_RDVAL; op_v <= 1'b1; st <= P_VAL; end
                        I_DIG: begin dg_i <= '0; st <= P_DIG; end
                        I_SKIP: ;
                        default: st <= pret;    // I_END
                    endcase
                    if (ity != I_END && !ovf) begin       // on to the next item
                        if (prog == PG_STATS) begin
                            if (si == 5'(NSTAT)) sk <= 2'd1;
                            else if (sk == 2'd3) begin sk <= '0; si <= si + 1'b1; end
                            else sk <= sk + 1'b1;
                        end else pstep <= pstep + 1'b1;
                    end
                end
                P_STR: begin
                    ps_i <= ps_i + 1'b1;
                    if (ps_i + 1'b1 == str_len(ps_id) || ovf || !em_room) st <= P_NEXT;
                end
                P_CONV: begin
                    bcd  <= dabble(bcd, dbin[63]);
                    dbin <= dbin << 1;
                    dcnt <= dcnt + 1'b1;
                    if (dcnt + 1'b1 == dwid) begin dg_i <= '0; st <= P_DIG; end
                end
                P_DIG: begin
                    dg_i <= dg_i + 1'b1;
                    if (dg_i + 1'b1 == dlen || !em_room) st <= P_NEXT;
                end
                P_KEY: begin
                    pk_i <= pk_i + 1'b1;
                    if (pk_i + 1'b1 == 9'(klen) || !em_room) st <= P_NEXT;
                end
                P_VAL: if (st_done) st <= P_NEXT;            // (bytes after an overflow are dropped)

                // ---- get, gets, gat, gats ----------------------------------------------------------
                G_START: begin
                    with_cas <= c_q == K_GETS || c_q == K_GATS;
                    u_resp <= '0;
                    if (nt < 5'd3) begin is_get_cmd <= 1'b0; pstr <= S_ERROR; st <= C_ERRSTR; end
                    else if (c_q == K_GAT || c_q == K_GATS) begin
                        ns <= ts[1]; nl <= tl[1]; nkind <= 2'd2; np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0;
                        ra <= ts[1]; cret <= G_GATX; st <= N_W;
                        kp <= ts[1] + tl[1];
                    end else begin
                        kp <= ts[0] + tl[0];
                        st <= G_SCAN;
                    end
                end
                G_GATX: begin
                    if (!nok) begin is_get_cmd <= 1'b0; pstr <= S_E_EXP; st <= C_ERRSTR; end
                    else begin e_rt <= mc_realtime(nval[31:0], now_s); st <= G_SCAN; end
                end
                G_SCAN: begin                    // the next key from kp
                    kcnt <= '0; crca <= '1; crcb <= '1;
                    ra <= kp; st <= G_SW;
                end
                G_SW: begin ra <= ra + 1'b1; st <= G_SRUN; end
                G_SRUN: begin                    // skip spaces, then take the key up to a space / the end
                    ra <= ra + 1'b1;
                    if (ra_q >= ce || (rq_rdata == 8'h20 && kcnt != 0) || kcnt > 9'd250) begin
                        kp <= ra_q;
                        klen <= kcnt[7:0];
                        if (kcnt > 9'd250) st <= G_LONG;
                        else if (kcnt == 0) st <= G_END;
                        else begin
                            evq[C_CMD_GET] <= 1'b1;
                            if (c_q == K_GAT || c_q == K_GATS) evq[C_CMD_TOUCH] <= 1'b1;
                            op <= OP_LOOKUP; cret <= G_LOOK; st <= C_OP;
                        end
                    end
                end
                G_LONG: begin                    // memcached drops the answers since the last get's
                    wp <= run; cmd_start <= run; u_resp <= 6'(S_E_FMT);
                    pstr <= S_E_FMT; st <= C_ERRSTR;
                end
                G_LOOK: begin
                    if (!hit) begin
                        evq[C_GET_MISSES] <= 1'b1;
                        if (c_q == K_GAT || c_q == K_GATS) evq[C_TOUCH_MISSES] <= 1'b1;
                        st <= G_SCAN;
                    end else begin
                        evq[C_GET_HITS] <= 1'b1;
                        if (c_q == K_GAT || c_q == K_GATS) begin
                            evq[C_TOUCH_HITS] <= 1'b1;
                            w_exptime <= e_rt; op <= OP_SETEXP; cret <= G_REF; st <= C_OP;
                        end else st <= G_REF;
                    end
                end
                G_REF: begin op <= OP_SETREF; cret <= G_VAL; st <= C_OP; end
                G_VAL: begin prog <= PG_VALUE; pstep <= '0; pret <= G_HIT; st <= P_NEXT; end
                G_HIT: st <= ovf ? C_NEXT : G_SCAN;
                G_END: begin pstr <= S_END; st <= C_ERRSTR; end

                // ---- set, add, replace, append, prepend, cas ---------------------------------------
                U_START: begin
                    noreply <= last_noreply;
                    have_slot <= 1'b0;
                    if (!((c_q == K_CAS) ? (nt == 5'd7 || nt == 5'd8) : (nt == 5'd6 || nt == 5'd7))) begin
                        pstr <= S_ERROR; st <= C_ERRSTR;
                    end else if (tl[1] > 11'(KEY_MAX)) begin
                        pstr <= S_E_FMT; st <= last_noreply ? C_NEXT : C_ERRSTR;
                    end else begin
                        klen <= tl[1][7:0]; ks <= ts[1]; kcnt <= '0; crca <= '1; crcb <= '1;
                        ra <= ts[1]; cret <= U_FLAGS; st <= K_W;
                    end
                end
                U_FLAGS: begin
                    ns <= ts[2]; nl <= tl[2]; nkind <= 2'd1; np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0;
                    ra <= ts[2]; cret <= U_EXP; st <= N_W;
                end
                U_EXP: begin
                    u_ok <= nok; u_flags <= nval[31:0];
                    ns <= ts[3]; nl <= tl[3]; nkind <= 2'd2; np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0;
                    ra <= ts[3]; cret <= U_VLEN; st <= N_W;
                end
                U_VLEN: begin
                    if (!nok) u_ok <= 1'b0;
                    u_exp <= nval[31:0];
                    ns <= ts[4]; nl <= tl[4]; nkind <= 2'd2; np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0;
                    ra <= ts[4]; cret <= U_CAS; st <= N_W;
                end
                U_CAS: begin
                    u_vlen <= nval[31:0];
                    if (!u_ok || !nok || nval[31] || nval[31:0] > 32'h7FFF_FFFD) begin
                        pstr <= S_E_FMT; st <= noreply ? C_NEXT : C_ERRSTR;
                    end else if (c_q == K_CAS) begin
                        ns <= ts[5]; nl <= tl[5]; nkind <= 2'd0; np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0;
                        ra <= ts[5]; cret <= U_SIZE; st <= N_W;
                    end else begin
                        nok <= 1'b1;
                        st <= U_SIZE;
                    end
                end
                U_SIZE: begin
                    u_cas <= nval;
                    e_rt <= mc_realtime(u_exp, now_s);
                    ds <= le + 1'b1;
                    dend <= 12'(le) + 12'd1 + 12'(u_vlen[11:0]) + 12'd2;
                    if (c_q == K_CAS && !nok) begin
                        pstr <= S_E_FMT; st <= noreply ? C_NEXT : C_ERRSTR;
                    end else if (32'(HDR) + 32'(klen) + u_vlen > 32'(ITEM_MAX)) begin
                        u_resp <= 6'(S_E_LARGE);
                        if (c_q == K_SET) begin op <= OP_LOOKUP; cret <= U_LDEL; st <= C_OP; end
                        else st <= U_LARGE;
                    end else begin
                        evq[C_CMD_SET] <= 1'b1;
                        size <= 12'(HDR) + 12'(klen) + u_vlen[11:0];
                        protect <= '1;
                        if (c_q == K_APPEND || c_q == K_PREPEND) st <= U_DCHK;
                        else begin op <= OP_ALLOC; cret <= U_ALLOCD; st <= C_OP; end
                    end
                end
                U_LDEL: begin                    // a failed set drops the key (memcached does)
                    if (hit) begin op <= OP_DEL; cret <= U_LARGE; st <= C_OP; end
                    else st <= U_LARGE;
                end
                U_LARGE: begin                   // too large / out of memory: swallow the data
                    pstr <= u_resp;
                    // (data not all there: the datagram ends after the answer)
                    if (32'(le) + 32'd3 + u_vlen > 32'(plen)) pos <= plen;
                    else pos <= 11'(32'(le) + 32'd3 + u_vlen);
                    st <= noreply ? C_NEXT : C_ERRSTR;
                end
                U_ALLOCD: begin
                    if (oom) begin
                        u_resp <= 6'(S_E_OOM_STORE);
                        if (c_q == K_SET) begin op <= OP_LOOKUP; cret <= U_LDEL; st <= C_OP; end
                        else st <= U_LARGE;
                    end else begin
                        have_slot <= 1'b1; slot <= alloc_addr;
                        st <= U_DCHK;
                    end
                end
                U_DCHK: begin                    // is the data all there, ending in "\r\n"?
                    if (32'(le) + 32'd3 + u_vlen > 32'(plen)) begin
                        pos <= plen;
                        if (have_slot) begin addr <= slot; op <= OP_KILL; cret <= C_NEXT; st <= C_OP; end
                        else st <= C_NEXT;
                    end else begin
                        pos <= dend[10:0];
                        ra <= ds + u_vlen[10:0]; cret <= U_DCHK2; st <= R1_W;
                    end
                end
                U_DCHK2: begin
                    u_ok <= rbyte == 8'h0D;
                    ra <= ds + u_vlen[10:0] + 11'd1; cret <= U_DCHK3; st <= R1_W;
                end
                U_DCHK3: begin
                    if (!(u_ok && rbyte == 8'h0A)) begin
                        u_resp <= 6'(S_E_CHUNK);
                        if (have_slot) begin addr <= slot; op <= OP_KILL; cret <= U_RESP; st <= C_OP; end
                        else st <= U_RESP;
                    end else if (c_q == K_APPEND || c_q == K_PREPEND) begin
                        op <= OP_LOOKUP; cret <= U_DEC; st <= C_OP;
                    end else begin
                        cp_src <= ds; cp_n <= u_vlen[10:0]; cp_dst <= 11'(klen);
                        ra <= ds; cret <= U_LOOK; st <= D_W;
                    end
                end
                U_LOOK: begin op <= OP_LOOKUP; cret <= U_DEC; st <= C_OP; end
                U_DEC: begin
                    if (c_q == K_APPEND || c_q == K_PREPEND) begin
                        if (!hit || 32'(HDR) + 32'(klen) + 32'(it_vlen) + u_vlen > 32'(ITEM_MAX)) begin
                            u_resp <= 6'(S_NOT_STORED); st <= U_RESP;
                        end else begin
                            size <= 12'(HDR) + 12'(klen) + 12'(it_vlen) + u_vlen[11:0];
                            protect <= it_addr;
                            op <= OP_ALLOC; cret <= U_APP; st <= C_OP;
                        end
                    end else begin
                        u_ok <= 1'b0;
                        case (c_q)
                            K_SET:     begin u_ok <= 1'b1; u_resp <= 6'(S_STORED); end
                            K_ADD:     begin u_ok <= !hit; u_resp <= hit ? 6'(S_NOT_STORED) : 6'(S_STORED); end
                            K_REPLACE: begin u_ok <= hit; u_resp <= hit ? 6'(S_STORED) : 6'(S_NOT_STORED); end
                            default: begin              // cas
                                if (!hit) begin u_resp <= 6'(S_NOT_FOUND); evq[C_CAS_MISSES] <= 1'b1; end
                                else if (it_cas == u_cas) begin u_ok <= 1'b1; u_resp <= 6'(S_STORED); evq[C_CAS_HITS] <= 1'b1; end
                                else begin u_resp <= 6'(S_EXISTS); evq[C_CAS_BADVAL] <= 1'b1; end
                            end
                        endcase
                        st <= U_WRITE;
                    end
                end
                U_APP: begin
                    if (oom) begin u_resp <= 6'(S_E_OOM_STORE); st <= U_RESP; end
                    else begin
                        slot <= alloc_addr; u_resp <= 6'(S_STORED);
                        if (c_q == K_APPEND) begin
                            cp_dst <= 11'(klen); cp_i <= '0; op <= OP_RDVAL; op_v <= 1'b1;
                            cret <= U_APPA; st <= V_RUN;
                        end else begin
                            cp_src <= ds; cp_n <= u_vlen[10:0]; cp_dst <= 11'(klen);
                            ra <= ds; cret <= U_APPB; st <= D_W;
                        end
                    end
                end
                U_APPA: begin                    // append: the new data after the old value
                    cp_src <= ds; cp_n <= u_vlen[10:0]; cp_dst <= 11'(klen) + 11'(it_vlen);
                    ra <= ds; cret <= U_APPC; st <= D_W;
                end
                U_APPB: begin                    // prepend: the old value after the new data
                    cp_dst <= 11'(klen) + u_vlen[10:0]; cp_i <= '0; op <= OP_RDVAL; op_v <= 1'b1;
                    cret <= U_APPC; st <= V_RUN;
                end
                U_APPC: begin
                    cas_ctr <= cas_ctr + 1'b1;
                    w_cas <= cas_ctr + 1'b1; w_exptime <= it_exptime; w_flags <= it_flags;
                    w_vlen <= it_vlen + u_vlen[15:0]; w_ref <= '0; addr <= slot;
                    op <= OP_WRITE; cret <= U_LINK; st <= C_OP;
                end
                U_WRITE: begin
                    if (!u_ok) begin addr <= slot; op <= OP_KILL; cret <= U_RESP; st <= C_OP; end
                    else begin
                        cas_ctr <= cas_ctr + 1'b1;
                        w_cas <= cas_ctr + 1'b1; w_exptime <= e_rt; w_flags <= u_flags;
                        w_vlen <= u_vlen[15:0]; w_ref <= '0; addr <= slot;
                        op <= OP_WRITE; cret <= U_LINK; st <= C_OP;
                    end
                end
                U_LINK: begin op <= hit ? OP_LINKHIT : OP_LINKNEW; cret <= U_RESP; st <= C_OP; end
                U_RESP: begin pstr <= u_resp; st <= noreply ? C_NEXT : C_ERRSTR; end

                // ---- incr, decr ----------------------------------------------------------------------
                A_START: begin
                    noreply <= last_noreply;
                    if (nt != 5'd4 && nt != 5'd5) begin pstr <= S_ERROR; st <= C_ERRSTR; end
                    else if (tl[1] > 11'(KEY_MAX)) begin pstr <= S_E_FMT; st <= last_noreply ? C_NEXT : C_ERRSTR; end
                    else begin
                        klen <= tl[1][7:0]; ks <= ts[1]; kcnt <= '0; crca <= '1; crcb <= '1;
                        ra <= ts[1]; cret <= A_DELTA; st <= K_W;
                    end
                end
                A_DELTA: begin
                    ns <= ts[2]; nl <= tl[2]; nkind <= 2'd0; np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0;
                    ra <= ts[2]; cret <= A_LOOK; st <= N_W;
                end
                A_LOOK: begin
                    delta <= nval;
                    if (!nok) begin pstr <= S_E_DELTA; st <= noreply ? C_NEXT : C_ERRSTR; end
                    else begin op <= OP_LOOKUP; cret <= A_VAL; st <= C_OP; np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0; nkind <= 2'd0; end
                end
                A_VAL: begin                     // (also: the parser takes the value's bytes here)
                    if (!hit) begin
                        evq[c_q == K_INCR ? C_INCR_MISSES : C_DECR_MISSES] <= 1'b1;
                        pstr <= S_NOT_FOUND; st <= noreply ? C_NEXT : C_ERRSTR;
                    end else if (it_vlen == 16'd0) begin
                        evq[c_q == K_INCR ? C_INCR_HITS : C_DECR_HITS] <= 1'b1;
                        pstr <= S_E_NONNUM; st <= noreply ? C_NEXT : C_ERRSTR;
                    end else if (!a_started) begin
                        evq[c_q == K_INCR ? C_INCR_HITS : C_DECR_HITS] <= 1'b1;
                        op <= OP_RDVAL; op_v <= 1'b1;
                    end else if (st_done) st <= A_VALD;
                end
                A_VALD: begin
                    if (!n_end_ok) begin pstr <= S_E_NONNUM; st <= noreply ? C_NEXT : C_ERRSTR; end
                    else begin
                        aval <= c_q == K_INCR ? n_end_v + delta : (delta > n_end_v ? 64'd0 : n_end_v - delta);
                        st <= A_CONV;
                    end
                end
                A_CONV: begin bcd <= '0; dcnt <= '0; dbin <= aval; st <= A_CONVD; end
                A_CONVD: begin
                    bcd  <= dabble(bcd, dbin[63]);
                    dbin <= dbin << 1;
                    dcnt <= dcnt + 1'b1;
                    if (dcnt == 7'd63) st <= A_FILL;
                end
                A_FILL: begin
                    if (16'(dlen) <= it_vlen) begin          // in place, padded with spaces
                        cp_dst <= 11'(klen); cp_i <= '0; fill_n <= it_vlen;
                        cret <= A_WRITE; st <= F_RUN;
                    end else begin
                        size <= 12'(HDR) + 12'(klen) + 12'(dlen); protect <= it_addr;
                        op <= OP_ALLOC; cret <= A_ALLOC; st <= C_OP;
                    end
                end
                A_WRITE: begin
                    cas_ctr <= cas_ctr + 1'b1;
                    w_cas <= cas_ctr + 1'b1; w_exptime <= it_exptime; w_flags <= it_flags;
                    w_vlen <= it_vlen; w_ref <= it_ref; addr <= it_addr;
                    op <= OP_WRITE; cret <= A_RESP; st <= C_OP;
                end
                A_ALLOC: begin
                    if (oom) begin pstr <= S_E_OOM; st <= noreply ? C_NEXT : C_ERRSTR; end
                    else begin
                        slot <= alloc_addr;
                        cp_dst <= 11'(klen); cp_i <= '0; fill_n <= 16'(dlen);
                        cret <= A_NEW; st <= F_RUN;
                    end
                end
                A_NEW: begin
                    cas_ctr <= cas_ctr + 1'b1;
                    w_cas <= cas_ctr + 1'b1; w_exptime <= it_exptime; w_flags <= it_flags;
                    w_vlen <= 16'(dlen); w_ref <= '0; addr <= slot;
                    op <= OP_WRITE; cret <= A_LINK; st <= C_OP;
                end
                A_LINK: begin op <= OP_LINKHIT; cret <= A_RESP; st <= C_OP; end
                A_NEWW: st <= A_RESP;
                A_RESP: begin
                    if (noreply) st <= C_NEXT;
                    else begin prog <= PG_DIG; pstep <= '0; pret <= C_NEXT; st <= P_NEXT; end
                end

                // ---- delete -------------------------------------------------------------------------
                X_START: begin
                    noreply <= nt > 5'd3 && last_noreply;
                    if (nt < 5'd3 || nt > 5'd5) begin pstr <= S_ERROR; st <= C_ERRSTR; end
                    else if (nt > 5'd3) begin ra <= ts[2]; cret <= X_ZERO; st <= R1_W; end
                    else st <= X_KEY;
                end
                X_ZERO: begin                    // "delete <key> 0" is the old form, still allowed
                    if (!((nt == 5'd4 && ((tl[2] == 11'd1 && rbyte == "0") || noreply)) ||
                          (nt == 5'd5 && tl[2] == 11'd1 && rbyte == "0" && noreply))) begin
                        pstr <= S_E_DEL; st <= noreply ? C_NEXT : C_ERRSTR;
                    end else st <= X_KEY;
                end
                X_KEY: begin
                    if (tl[1] > 11'(KEY_MAX)) begin pstr <= S_E_FMT; st <= noreply ? C_NEXT : C_ERRSTR; end
                    else begin
                        klen <= tl[1][7:0]; ks <= ts[1]; kcnt <= '0; crca <= '1; crcb <= '1;
                        ra <= ts[1]; cret <= X_LOOK; st <= K_W;
                    end
                end
                X_LOOK: begin op <= OP_LOOKUP; cret <= X_DEL; st <= C_OP; end
                X_DEL: begin
                    if (!hit) begin
                        evq[C_DELETE_MISSES] <= 1'b1;
                        pstr <= S_NOT_FOUND; st <= noreply ? C_NEXT : C_ERRSTR;
                    end else begin
                        evq[C_DELETE_HITS] <= 1'b1;
                        pstr <= S_DELETED; op <= OP_DEL; cret <= X_ZERO2; st <= C_OP;
                    end
                end
                X_ZERO2: st <= noreply ? C_NEXT : C_ERRSTR;

                // ---- touch ----------------------------------------------------------------------------
                T_START: begin
                    noreply <= last_noreply;
                    if (nt != 5'd4 && nt != 5'd5) begin pstr <= S_ERROR; st <= C_ERRSTR; end
                    else if (tl[1] > 11'(KEY_MAX)) begin pstr <= S_E_FMT; st <= last_noreply ? C_NEXT : C_ERRSTR; end
                    else begin
                        klen <= tl[1][7:0]; ks <= ts[1]; kcnt <= '0; crca <= '1; crcb <= '1;
                        ra <= ts[1]; cret <= T_EXP; st <= K_W;
                    end
                end
                T_EXP: begin
                    ns <= ts[2]; nl <= tl[2]; nkind <= 2'd2; np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0;
                    ra <= ts[2]; cret <= T_LOOK; st <= N_W;
                end
                T_LOOK: begin
                    if (!nok) begin pstr <= S_E_EXP; st <= noreply ? C_NEXT : C_ERRSTR; end
                    else begin
                        evq[C_CMD_TOUCH] <= 1'b1;
                        e_rt <= mc_realtime(nval[31:0], now_s);
                        op <= OP_LOOKUP; cret <= T_SET; st <= C_OP;
                    end
                end
                T_SET: begin
                    if (!hit) begin
                        evq[C_TOUCH_MISSES] <= 1'b1;
                        pstr <= S_NOT_FOUND; st <= noreply ? C_NEXT : C_ERRSTR;
                    end else begin
                        evq[C_TOUCH_HITS] <= 1'b1;
                        w_exptime <= e_rt; op <= OP_SETEXP; cret <= T_REF; st <= C_OP;
                    end
                end
                T_REF: begin pstr <= S_TOUCHED; op <= OP_SETREF; cret <= X_ZERO2; st <= C_OP; end

                // ---- flush_all -------------------------------------------------------------------------
                F_START: begin
                    noreply <= last_noreply;
                    if (nt < 5'd2 || nt > 5'd4) begin pstr <= S_ERROR; st <= C_ERRSTR; end
                    else if (nt != (last_noreply ? 5'd3 : 5'd2)) begin
                        ns <= ts[1]; nl <= tl[1]; nkind <= 2'd2; np <= '0; nneg <= 1'b0; novf <= 1'b0; nmag <= '0;
                        ra <= ts[1]; cret <= F_NUM; st <= N_W;
                    end else begin
                        nok <= 1'b1; nval <= '0; st <= F_NUM;
                    end
                end
                F_NUM: begin
                    if (!nok) begin pstr <= S_E_EXP; st <= noreply ? C_NEXT : C_ERRSTR; end
                    else begin
                        evq[C_CMD_FLUSH] <= 1'b1;
                        if (!nval[31] && nval[31:0] != 0 && mc_realtime(nval[31:0], now_s) - 32'd1 > now_s) begin
                            flush_at <= mc_realtime(nval[31:0], now_s) - 32'd1;
                            flush_pend <= 1'b1;
                        end else begin           // now (memcached takes a cas number for it)
                            cas_ctr <= cas_ctr + 1'b1;
                            fcas <= cas_ctr + 1'b1;
                            flush_pend <= 1'b0;
                        end
                        pstr <= S_OK; st <= noreply ? C_NEXT : C_ERRSTR;
                    end
                end
                default: st <= C_IDLE;
            endcase
        end
    end

    // A_VAL: the value read has been asked for
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)               a_started <= 1'b0;
        else if (st != A_VAL)     a_started <= 1'b0;
        else if (hit && it_vlen != 0) a_started <= 1'b1;
endmodule
