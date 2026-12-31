// The ML-KEM board's network side on netstack's UDP app interface: one port (28910), a request a
// datagram, a reply to each (mlkem/README.md "Protocol"; host/mk_host.py speaks it).
//
//   'W' off(16) data...            write the bytes into IN at off (ek, c or dk; seeds at 0xF00)
//                                  -> 'M' 'K' 'W' 0 off(16) n(16); n = bytes written (what fits
//                                  below 0x1000, the end of IN)
//   'G' job set flags seq(16)      run a job: job 'K' keygen, 'E' encaps, 'D' decaps, 'L' load dk;
//                                  set 0/1/2 = ML-KEM-512/768/1024; flags bit 0: seeds from IN
//                                  (test mode only) -> 'M' 'K' 'G' status job set flags 0 seq(16)
//                                  len(16) clocks(32), when it is done
//   'R' off(16) n(16)              read OUT (what the last job gave: ek, c || K, K), n <= 1024,
//                                  clipped to the output -> 'M' 'K' 'R' 0 off(16) n(16) bytes
//   'Q'                            -> 'M' 'K' 'S' 0 and 41 counters (32-bit, mk_host.STATS)
//   'B' on                         the bench on (1) or off (0) -> the counters
//   'T'                            test mode only: the TRNG's raw buffer -> 'M' 'K' 'T' status
//                                  raw bits made(32) and 256 bytes (status 3 and nothing else
//                                  outside test mode; status 6 with the bytes after a health
//                                  test failed)
// Numbers are big-endian. A datagram too short for its request, or with an unknown first byte, is
// counted (bad) and not answered.
//
// One request at a time: from the datagram's first byte until its reply has gone to the stack.
// Datagrams that come meanwhile are taken and dropped (counted), so the stack is never kept
// waiting on a reply (netstack's contract: take m_* whenever you can; it can't send while it
// delivers). The only wait is at a request's first byte for the grant (the engine idle, which
// never depends on the network). The PC client sends a request, waits for the reply, and sends
// again after a timeout.
module mk_udp import mk_pkg::*; #(
    parameter logic [15:0] PORT = 16'd28910
)(
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic                  m_tvalid,
    output logic                  m_tready,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    output logic                  s_tvalid,
    input  logic                  s_tready,
    output logic [7:0]            s_tdata,
    output logic                  s_tlast,
    output net_pkg::udp_tx_meta_t s_tuser,
    // the core
    output logic                  na_req,
    input  logic                  na_gnt,
    output logic                  n_we,
    output logic [13:0]           n_addr,
    output logic [7:0]            n_wdata,
    input  logic [7:0]            n_rdata,
    output logic [7:0]            t_addr,
    input  logic [7:0]            t_data,
    output logic                  j_go,
    output logic [1:0]            j_ps,
    output logic [2:0]            j_job,
    output logic                  j_det,
    input  logic                  j_done,
    input  logic [3:0]            j_status,
    input  logic [11:0]           j_len,
    input  logic [31:0]           j_cyc,
    input  logic [11:0]           out_len,
    input  logic                  test_mode,
    input  logic                  trng_fail,
    input  logic [31:0]           trng_bits,
    output logic                  bench_on,
    output logic                  bench_off,
    input  logic [31:0]           stv [64],
    output logic [31:0]           n_req,
    output logic [31:0]           n_bad,
    output logic [31:0]           n_drop
);
    typedef enum logic [1:0] {R_FIRST, R_BODY, R_DROP} rst_t;
    typedef enum logic [2:0] {T_IDLE, T_W, T_G, T_R, T_S, T_T} tk_t;
    rst_t        rs;
    logic        rq;                     // a request is being served (until its reply is handed over)
    logic [10:0] bi;                     // byte of the datagram
    logic [7:0]  op;
    logic [7:0]  hb [6];
    logic [31:0] cip;
    logic [15:0] cport;
    logic        jwait;                  // a job runs for this request
    tk_t         rk;                     // the reply to send
    logic        rgo;                    // ... is ready
    logic [15:0] r_off, r_n;
    logic [3:0]  g_st;
    logic [11:0] g_len;
    logic [31:0] g_cyc;
    logic [31:0] t_bits;
    logic        t_tm;                   // test mode when the 'T' came (its reply's length)
    logic        tx_on, tx_end;          // a reply is going out / its last byte is taken

    function automatic logic needs(input logic [7:0] o);
        return o == "W" || o == "G" || o == "R" || o == "T";
    endfunction
    wire first_ours = m_tuser.dport == PORT;
    // (the grant only counts with the request up: the core takes it back a clock after a request
    // goes, and a request starting in that clock must not ride on it - formal/mk_udp found that)
    wire wait_gnt   = rs == R_FIRST && m_tvalid && first_ours && !rq && needs(m_tdata) && !(na_gnt && na_req);
    assign m_tready = !wait_gnt;
    wire take = m_tvalid && m_tready;

    // the W payload straight into IN (0x000..0xFFF); bytes that would fall past it are dropped,
    // not wrapped or run on into OUT, and the reply's n says how many were written
    wire [15:0] w_off = {hb[1], hb[2]};
    wire [16:0] w_at  = 17'(w_off) + 17'(bi - 11'd3);
    assign n_we    = rs == R_BODY && take && op == "W" && bi >= 11'd3 && w_at < 17'h1000;
    assign n_wdata = m_tdata;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; rq <= 1'b0; bi <= '0; op <= '0; cip <= '0; cport <= '0; jwait <= 1'b0;
            for (int i = 0; i < 6; i++) hb[i] <= '0;
            rk <= T_IDLE; rgo <= 1'b0; r_off <= '0; r_n <= '0; g_st <= '0; g_len <= '0; g_cyc <= '0; t_bits <= '0; t_tm <= 1'b0;
            na_req <= 1'b0; j_go <= 1'b0; j_ps <= '0; j_job <= '0; j_det <= 1'b0; bench_on <= 1'b0; bench_off <= 1'b0;
            n_req <= '0; n_bad <= '0; n_drop <= '0;
        end else begin
            j_go <= 1'b0; bench_on <= 1'b0; bench_off <= 1'b0;
            if (wait_gnt) na_req <= 1'b1;
            if (take) begin
                case (rs)
                    R_FIRST: begin
                        bi <= 11'd1; op <= m_tdata;
                        if (!first_ours) rs <= R_DROP;
                        else if (rq) begin rs <= R_DROP; n_drop <= n_drop + 1'b1; end
                        else begin
                            rs <= R_BODY; rq <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            if (needs(m_tdata)) na_req <= 1'b1;
                        end
                    end
                    R_BODY: begin
                        if (bi < 11'd6) hb[bi[2:0]] <= m_tdata;
                        bi <= bi + 1'b1;
                    end
                    default: ;
                endcase
                if (m_tlast) begin
                    rs <= R_FIRST;
                    // the request is all in: act (rs == R_FIRST here means a one-byte datagram)
                    if (rs == R_BODY || (rs == R_FIRST && first_ours && !rq)) begin
                        automatic logic [7:0]  o  = (rs == R_FIRST) ? m_tdata : op;
                        automatic logic [10:0] n  = (rs == R_FIRST) ? 11'd1 : bi + 1'b1;
                        automatic logic [7:0]  h1 = (bi == 11'd1) ? m_tdata : hb[1];
                        automatic logic [7:0]  h2 = (bi == 11'd2) ? m_tdata : hb[2];
                        automatic logic [7:0]  h3 = (bi == 11'd3) ? m_tdata : hb[3];
                        automatic logic [7:0]  h4 = (bi == 11'd4) ? m_tdata : hb[4];
                        automatic logic [7:0]  h5 = (bi == 11'd5) ? m_tdata : hb[5];
                        n_req <= n_req + 1'b1;
                        if (o == "W" && n >= 11'd3) begin
                            automatic logic [15:0] off  = {h1, h2};
                            automatic logic [15:0] room = (off >= 16'h1000) ? 16'd0 : 16'h1000 - off;
                            automatic logic [15:0] got  = 16'(n - 11'd3);
                            rk <= T_W; rgo <= 1'b1; r_off <= off; r_n <= (got > room) ? room : got;
                        end else if (o == "G" && n >= 11'd6) begin
                            j_go <= 1'b1; jwait <= 1'b1; rk <= T_G;
                            j_job <= (h1 == "K") ? J_KEYGEN : (h1 == "E") ? J_ENC : (h1 == "D") ? J_DEC :
                                     (h1 == "L") ? J_LOAD : 3'd7;
                            j_ps <= (h2 > 8'd2) ? 2'd3 : h2[1:0];
                            j_det <= h3[0];
                            hb[1] <= h1; hb[2] <= h2; hb[3] <= h3; hb[4] <= h4; hb[5] <= h5;
                        end else if (o == "R" && n >= 11'd5) begin
                            automatic logic [15:0] off = {h1, h2};
                            automatic logic [15:0] want = {h3, h4};
                            automatic logic [15:0] have = (off >= 16'(out_len)) ? 16'd0 : 16'(out_len) - off;
                            if (want > 16'd1024) want = 16'd1024;
                            rk <= T_R; rgo <= 1'b1; r_off <= off; r_n <= (want > have) ? have : want;
                        end else if (o == "Q") begin
                            rk <= T_S; rgo <= 1'b1;
                        end else if (o == "B" && n >= 11'd2) begin
                            if (h1[0]) bench_on <= 1'b1; else bench_off <= 1'b1;
                            rk <= T_S; rgo <= 1'b1;
                        end else if (o == "T") begin
                            rk <= T_T; rgo <= 1'b1; t_bits <= trng_bits; t_tm <= test_mode;
                        end else begin
                            n_bad <= n_bad + 1'b1;
                            rq <= 1'b0; na_req <= 1'b0;
                        end
                    end
                end
            end
            if (jwait && j_done) begin
                jwait <= 1'b0; rgo <= 1'b1; g_st <= j_status; g_len <= j_len; g_cyc <= j_cyc;
            end
            if (tx_end) begin
                rq <= 1'b0; na_req <= 1'b0; rgo <= 1'b0; rk <= T_IDLE;
            end
        end
    end

    // ================================================================================================
    // replies
    // ================================================================================================
    logic [10:0] tb;                     // byte of the reply
    logic [10:0] hl, tl;                 // header length, total length
    logic [12:0] hold;                   // the last frame's wire time
    // data bytes (R: OUT, T: the TRNG buffer) through a 4-deep queue, read a clock ahead
    logic [10:0] dr;                     // data reads issued
    logic        dv;                     // a read is out
    logic [7:0]  dq [4];
    logic [1:0]  dq_w, dq_r;
    logic [2:0]  dq_n;
    wire         fire = s_tvalid && s_tready;
    wire         in_data = tb >= hl;
    wire [10:0]  nd = tl - hl;
    wire         d_iss = tx_on && dr != nd && (3'(dq_n) + 3'(dv) < 3'd3);
    assign n_addr = (rs == R_BODY) ? 14'(w_at) : 14'h1000 + 14'(r_off) + 14'(dr);
    assign t_addr = 8'(dr);
    always_comb begin
        case (rk)
            T_W: begin hl = 11'd8;  tl = 11'd8; end
            T_G: begin hl = 11'd16; tl = 11'd16; end
            T_R: begin hl = 11'd8;  tl = 11'd8 + 11'(r_n); end
            T_S: begin hl = 11'd168; tl = 11'd168; end
            default: begin hl = 11'd8; tl = t_tm ? 11'd264 : 11'd8; end
        endcase
    end
    always_comb begin
        automatic logic [7:0] k = (rk == T_W) ? "W" : (rk == T_G) ? "G" : (rk == T_R) ? "R" : (rk == T_S) ? "S" : "T";
        automatic logic [7:0] o = 8'(tb) - 8'd4;
        automatic logic [31:0] v = stv[o[7:2]];
        s_tdata = 8'd0;
        if (in_data) s_tdata = dq[dq_r];
        else if (tb == 11'd0) s_tdata = "M";
        else if (tb == 11'd1) s_tdata = "K";
        else if (tb == 11'd2) s_tdata = k;
        else case (rk)
            T_W, T_R: case (tb[2:0])
                3'd3: s_tdata = 8'd0;
                3'd4: s_tdata = r_off[15:8];
                3'd5: s_tdata = r_off[7:0];
                3'd6: s_tdata = (rk == T_W) ? r_n[15:8] : r_n[15:8];
                default: s_tdata = r_n[7:0];
            endcase
            T_G: case (tb[3:0])
                4'd3:  s_tdata = 8'(g_st);
                4'd4:  s_tdata = hb[1];
                4'd5:  s_tdata = hb[2];
                4'd6:  s_tdata = hb[3];
                4'd7:  s_tdata = 8'd0;
                4'd8:  s_tdata = hb[4];
                4'd9:  s_tdata = hb[5];
                4'd10: s_tdata = 8'(g_len >> 8);
                4'd11: s_tdata = g_len[7:0];
                4'd12: s_tdata = g_cyc[31:24];
                4'd13: s_tdata = g_cyc[23:16];
                4'd14: s_tdata = g_cyc[15:8];
                default: s_tdata = g_cyc[7:0];
            endcase
            T_S: s_tdata = (tb == 11'd3) ? 8'd0 : v[8 * (3 - int'(o[1:0])) +: 8];
            default: case (tb[2:0])          // T_T
                3'd3: s_tdata = !t_tm ? 8'(ST_TESTMODE) : trng_fail ? 8'(ST_TRNG) : 8'd0;
                3'd4: s_tdata = t_tm ? t_bits[31:24] : 8'd0;
                3'd5: s_tdata = t_tm ? t_bits[23:16] : 8'd0;
                3'd6: s_tdata = t_tm ? t_bits[15:8] : 8'd0;
                default: s_tdata = t_tm ? t_bits[7:0] : 8'd0;
            endcase
        endcase
    end
    assign s_tvalid = tx_on && (!in_data || dq_n != 3'd0);
    assign s_tlast  = tb == tl - 11'd1;
    assign tx_end   = fire && s_tlast;
    always_ff @(posedge clk) if (dv) dq[dq_w] <= (rk == T_T) ? t_data : n_rdata;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_on <= 1'b0; tb <= '0; hold <= '0; s_tuser <= '0; dr <= '0; dv <= 1'b0; dq_w <= '0; dq_r <= '0; dq_n <= '0;
        end else begin
            dv <= d_iss;
            if (d_iss) dr <= dr + 1'b1;
            if (dv) dq_w <= dq_w + 1'b1;
            dq_n <= dq_n + 3'(dv) - 3'(fire && in_data);
            if (fire && in_data) dq_r <= dq_r + 1'b1;
            if (!tx_on) begin
                if (rgo && rk != T_IDLE && hold == '0) begin
                    tx_on <= 1'b1; tb <= '0; dr <= '0; dq_w <= '0; dq_r <= '0; dq_n <= '0;
                    s_tuser <= '{cip, cport, PORT};
                end
            end else if (fire) begin
                tb <= tb + 1'b1;
                if (s_tlast) tx_on <= 1'b0;
            end
            // the frame's wire time: (payload + 66) bytes at 4 clocks a byte
            if (tx_end) hold <= 13'((32'(tl) + 66) * 4);
            else if (hold != '0) hold <= hold - 1'b1;
        end
    end
endmodule
