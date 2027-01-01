// The mapper's network side on netstack's UDP app interface (slam/README.md "Protocol"), port 28960.
// Every datagram starts 'S' 'L' and a command byte; numbers are big-endian (sl_model has the byte
// layouts: scan_bytes, cfg_bytes, reply_bytes).
//   'S' scan:   'S' 'L' 'S' 0, seq(32) ox(32) oy(32) oth(16) n(16) a0(16) da(16), then n ranges
//               (16 bits, mm): 1 <= n <= 720 and the length 24 + 2n, else dropped (bad). The ranges
//               go into a free buffer of the two as they come; with none free (the core busy with
//               one, the next waiting) the scan is dropped (counted). The core takes the buffers
//               in order; each result goes to the sender of the latest scan as 'S' 'L' 'P' (42 bytes).
//   'C' config: 'S' 'L' 'C' + 25 bytes: the core takes it at its next scan or reset. Answered
//               with the counters.
//   'R' reset:  clear the map, restart from the start pose (when the core is free). Answered with
//               the counters (resets counts when the clear is done).
//   'M' map:    'S' 'L' 'M' row(16): answered 'S' 'L' 'M' row(16) + the 1024 cells (int8) of rows
//               row and row + 1 (row taken mod 512; the core lends its map port between scans).
//   'Q':        answered 'S' 'L' 'Q' 0 + 16 counters (sl_model.STATS).
// A reply waits until no received frame waits in the stack and the last one has gone out (the
// stack takes nothing in while a reply is going out: ldpc/rtl/ld_udp.sv, wifi/'s gotcha). A result
// that hasn't started out when the next is ready is replaced by it (counted).
module sl_udp import sl_pkg::*; #(
    parameter logic [15:0] PORT = 16'd28960
)(
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic                  m_tvalid,
    output logic                  m_tready,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    input  logic                  rx_pend,
    output logic                  s_tvalid,
    input  logic                  s_tready,
    output logic [7:0]            s_tdata,
    output logic                  s_tlast,
    output net_pkg::udp_tx_meta_t s_tuser,
    // to the core
    output cfg_t                  cfg,
    output logic                  scan_rdy,
    output logic                  scan_buf,
    output hdr_t                  scan_hdr,
    input  logic                  scan_take,
    input  logic                  scan_done,
    input  res_t                  res,
    input  logic [10:0]           rr_addr,
    output logic [15:0]           rr_data,
    output logic                  clr_req,
    output logic                  mr_req,
    input  logic                  mr_gnt,
    output logic [11:0]           mr_addr,
    input  logic [255:0]          mr_rd0, mr_rd1,
    // counters
    input  logic [31:0]           stv [16],   // the core's (the rest of the 16 are filled here)
    output logic [31:0]           n_drop
);
    assign m_tready = 1'b1;

    // ---- the range buffers ---------------------------------------------------------------------------
    logic        rw_we;
    logic [10:0] rw_addr;
    logic [15:0] rw_data;
    sl_ram_dp #(.AW (11), .DW (16)) u_ranges (.clk, .a_we (rw_we), .a_addr (rw_addr), .a_wd (rw_data),
                                              .b_addr (rr_addr), .b_rd (rr_data));
    logic [1:0]  bst [2];                 // 0 free, 1 ready, 2 with the core
    hdr_t        bh [2];
    logic        nextb;                   // the buffer the core takes next
    logic        curb;                    // the one it has
    assign scan_rdy = bst[nextb] == 2'd1;
    assign scan_buf = nextb;
    assign scan_hdr = bh[nextb];

    // ---- receive ---------------------------------------------------------------------------------------
    typedef enum logic [2:0] {R_FIRST, R_HDR, R_DATA, R_CFG, R_ROW, R_SKIP} rst_t;
    rst_t        rs;
    logic [4:0]  hi;
    logic [7:0]  hb [24];
    logic [10:0] rlen;
    logic        wb;                      // the buffer being filled
    logic [9:0]  ri;
    logic        rlo;
    logic [7:0]  rhi;
    logic [7:0]  cb [25];
    logic [4:0]  ci;
    logic        c_apply;
    logic [31:0] n_bad, n_dgram, n_cfg, n_rep, n_mreads, n_repdrop;
    logic [31:0] rip, qip, mip;           // where results, counters, map rows go
    logic [15:0] rport, qport, mport;
    logic        q_req, m_pend, q_take, m_take;
    logic [15:0] m_row;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; hi <= '0; rlen <= '0; wb <= 1'b0; ri <= '0; rlo <= 1'b0; rhi <= '0; ci <= '0;
            c_apply <= 1'b0; cfg <= CFG_DEF; clr_req <= 1'b0; rw_we <= 1'b0; rw_addr <= '0; rw_data <= '0;
            n_bad <= '0; n_dgram <= '0; n_cfg <= '0; n_drop <= '0; rip <= '0; qip <= '0; mip <= '0;
            rport <= '0; qport <= '0; mport <= '0; q_req <= 1'b0; m_pend <= 1'b0; m_row <= '0;
            bst[0] <= 2'd0; bst[1] <= 2'd0; bh[0] <= '0; bh[1] <= '0; nextb <= 1'b0; curb <= 1'b0;
            for (int k = 0; k < 24; k++) hb[k] <= '0;
            for (int k = 0; k < 25; k++) cb[k] <= '0;
        end else begin
            rw_we <= 1'b0; clr_req <= 1'b0; c_apply <= 1'b0;
            if (q_take) q_req <= 1'b0;
            if (m_take) m_pend <= 1'b0;
            if (scan_take) begin bst[nextb] <= 2'd2; curb <= nextb; nextb <= !nextb; end
            if (scan_done) bst[curb] <= 2'd0;
            if (c_apply) begin
                automatic logic [31:0] sx = {cb[13], cb[14], cb[15], cb[16]};
                automatic logic [31:0] sy = {cb[17], cb[18], cb[19], cb[20]};
                cfg <= '{k: (cb[0] > 8'(KMAX)) ? 4'(KMAX) : cb[0][3:0], step: {cb[1], cb[2]}, lxy: cb[3],
                         lth: cb[4], locc: cb[5][6:0], lfree: cb[6][6:0], lmax: cb[7][6:0], rmin: {cb[8], cb[9]},
                         rmax: {cb[10], cb[11]}, match: cb[12][0], map: cb[12][1],
                         sx: (sx > 32'(PMAX)) ? 17'(PMAX) : 17'(sx), sy: (sy > 32'(PMAX)) ? 17'(PMAX) : 17'(sy),
                         sth: {cb[21], cb[22]}, gap: cb[23], ldyn: cb[24][6:0]};
                n_cfg <= n_cfg + 1'b1;
                q_req <= 1'b1;
            end
            if (m_tvalid) begin
                case (rs)
                    R_FIRST: begin
                        hb[0] <= m_tdata; hi <= 5'd1; rlen <= m_tuser.len;
                        if (m_tuser.dport == PORT) begin n_dgram <= n_dgram + 1'b1; rs <= R_HDR; end
                        else rs <= R_SKIP;
                    end
                    R_HDR: begin
                        hb[hi] <= m_tdata;
                        hi <= hi + 1'b1;
                        if (hi == 5'd2) begin              // the command
                            if (hb[0] != "S" || hb[1] != "L") begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                            else case (m_tdata)
                                "S": if (rlen < 11'd26) begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                                "C": if (rlen == 11'd28) begin
                                    rs <= R_CFG; ci <= '0; qip <= m_tuser.sip; qport <= m_tuser.sport;
                                end else begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                                "R": begin
                                    clr_req <= 1'b1; q_req <= 1'b1; qip <= m_tuser.sip; qport <= m_tuser.sport;
                                    rs <= R_SKIP;
                                end
                                "Q": begin q_req <= 1'b1; qip <= m_tuser.sip; qport <= m_tuser.sport; rs <= R_SKIP; end
                                "M": if (rlen == 11'd5 && !m_pend) begin
                                    rs <= R_ROW; mip <= m_tuser.sip; mport <= m_tuser.sport;
                                end else begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                                default: begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                            endcase
                        end
                        if (hi == 5'd23) begin             // the scan header's last byte
                            automatic logic [15:0] n = {hb[18], hb[19]};
                            automatic logic        free0 = bst[0] == 2'd0, free1 = bst[1] == 2'd0;
                            if (n == '0 || n > 16'(NBMAX) || rlen != 11'(24 + 2 * int'(n))) begin
                                rs <= R_SKIP; n_bad <= n_bad + 1'b1;
                            end else if (!free0 && !free1) begin
                                rs <= R_SKIP; n_drop <= n_drop + 1'b1;
                            end else begin
                                // a free buffer (both free: the one the core takes next)
                                automatic logic b = (free0 && free1) ? nextb : free1;
                                wb <= b; ri <= '0; rlo <= 1'b0; rs <= R_DATA;
                                bh[b] <= '{seq: {hb[4], hb[5], hb[6], hb[7]}, ox: {hb[8], hb[9], hb[10], hb[11]},
                                           oy: {hb[12], hb[13], hb[14], hb[15]}, oth: {hb[16], hb[17]},
                                           n: 10'(n), a0: {hb[20], hb[21]}, da: {hb[22], m_tdata}};
                                rip <= m_tuser.sip; rport <= m_tuser.sport;
                            end
                        end
                    end
                    R_DATA: begin
                        if (!rlo) rhi <= m_tdata;
                        else begin
                            rw_we <= 1'b1; rw_addr <= {wb, ri}; rw_data <= {rhi, m_tdata}; ri <= ri + 1'b1;
                        end
                        rlo <= !rlo;
                    end
                    R_CFG: if (ci != 5'd25) begin cb[ci] <= m_tdata; ci <= ci + 1'b1; end
                    R_ROW: begin
                        if (hi == 5'd3) m_row[15:8] <= m_tdata;
                        else begin m_row[7:0] <= m_tdata; m_pend <= 1'b1; end
                        hi <= hi + 1'b1;
                    end
                    default: ;
                endcase
                if (m_tlast) begin
                    rs <= R_FIRST;
                    if (rs == R_CFG) c_apply <= 1'b1;
                    if (rs == R_DATA) bst[wb] <= 2'd1;
                end
            end
        end
    end

    // ---- replies ----------------------------------------------------------------------------------------
    typedef enum logic [2:0] {T_IDLE, T_P, T_Q, T_MWAIT, T_MHDR, T_MFETCH, T_MLOAD, T_MDATA} tst_t;
    tst_t         tx_st;
    logic         p_req;
    res_t         p_res, a_res;
    logic [1:0]   p_mode;
    logic [10:0]  bi;
    logic [255:0] wreg;
    logic [12:0]  hold;
    logic [31:0]  st_all [16];
    wire          fire = s_tvalid && s_tready;
    wire          may_go = !rx_pend && hold == '0;
    always_comb begin
        for (int i = 0; i < 16; i++) st_all[i] = stv[i];
        st_all[1] = n_bad; st_all[2] = n_drop; st_all[3] = n_rep; st_all[9] = n_mreads; st_all[10] = n_cfg;
        st_all[11] = n_dgram; st_all[15] = n_repdrop;
    end
    logic [335:0] pvec;
    logic [543:0] qvec;
    always_comb begin
        pvec = {"SLP", 6'd0, p_mode, a_res.seq, 15'd0, a_res.x, 15'd0, a_res.y, a_res.th, 15'd0, a_res.drx,
                15'd0, a_res.dry, a_res.drth, a_res.score, {{3{a_res.dx[4]}}, a_res.dx}, {{3{a_res.dy[4]}}, a_res.dy},
                {{3{a_res.k[4]}}, a_res.k}, 8'd0, 6'd0, a_res.used, a_res.clocks};
        qvec = {"SLQ", 8'd0, 512'd0};
        for (int i = 0; i < 16; i++) qvec[32 * (15 - i) +: 32] = st_all[i];
    end
    wire [9:0] mb = bi[9:0];                       // the map byte
    wire [8:0] mrow = m_row[8:0] + 9'(mb[9]);
    assign mr_addr = {mrow, mb[8:6]};
    always_comb begin
        s_tdata = 8'd0; s_tlast = 1'b0;
        case (tx_st)
            T_P: begin s_tdata = pvec[8 * (41 - int'(bi)) +: 8]; s_tlast = bi == 11'd41; end
            T_Q: begin s_tdata = qvec[8 * (67 - int'(bi)) +: 8]; s_tlast = bi == 11'd67; end
            T_MHDR: case (bi[2:0])
                3'd0: s_tdata = "S";
                3'd1: s_tdata = "L";
                3'd2: s_tdata = "M";
                3'd3: s_tdata = m_row[15:8];
                default: s_tdata = m_row[7:0];
            endcase
            T_MDATA: begin s_tdata = wreg[8 * mb[4:0] +: 8]; s_tlast = mb == 10'd1023; end
            default: ;
        endcase
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st <= T_IDLE; s_tvalid <= 1'b0; s_tuser <= '0; bi <= '0; hold <= '0; p_req <= 1'b0; p_res <= '0;
            a_res <= '0; p_mode <= '0; wreg <= '0; mr_req <= 1'b0; q_take <= 1'b0; m_take <= 1'b0;
            n_rep <= '0; n_mreads <= '0; n_repdrop <= '0;
        end else begin
            q_take <= 1'b0; m_take <= 1'b0;
            if (scan_done) begin
                if (p_req) n_repdrop <= n_repdrop + 1'b1;
                p_req <= 1'b1; p_res <= res;
            end
            case (tx_st)
                T_IDLE: if (may_go) begin
                    if (p_req && !scan_done) begin
                        p_req <= 1'b0; a_res <= p_res; p_mode <= {cfg.map, cfg.match}; n_rep <= n_rep + 1'b1;
                        tx_st <= T_P; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{rip, rport, PORT};
                    end else if (q_req && !q_take) begin
                        q_take <= 1'b1;
                        tx_st <= T_Q; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{qip, qport, PORT};
                    end else if (m_pend && !m_take) begin
                        tx_st <= T_MWAIT; mr_req <= 1'b1;
                    end
                end
                T_P, T_Q: if (fire) begin
                    bi <= bi + 1'b1;
                    if (s_tlast) begin s_tvalid <= 1'b0; tx_st <= T_IDLE; end
                end
                T_MWAIT: if (mr_gnt) begin
                    tx_st <= T_MHDR; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{mip, mport, PORT};
                end
                T_MHDR: if (fire) begin
                    bi <= bi + 1'b1;
                    if (bi == 11'd4) begin s_tvalid <= 1'b0; bi <= '0; tx_st <= T_MFETCH; end
                end
                T_MFETCH: tx_st <= T_MLOAD;      // mr_addr is on the map port; it answers next clock
                T_MLOAD: begin
                    wreg <= mb[5] ? mr_rd1 : mr_rd0; s_tvalid <= 1'b1; tx_st <= T_MDATA;
                end
                default: if (fire) begin        // T_MDATA
                    bi <= bi + 1'b1;
                    if (s_tlast) begin
                        s_tvalid <= 1'b0; tx_st <= T_IDLE; mr_req <= 1'b0; m_take <= 1'b1;
                        n_mreads <= n_mreads + 1'b1;
                    end else if (mb[4:0] == 5'd31) begin s_tvalid <= 1'b0; tx_st <= T_MFETCH; end
                end
            endcase
            // wire time of the frame that just went: (payload + 66) bytes, 4 clocks a byte
            if (fire && s_tlast)
                hold <= (tx_st == T_P) ? 13'((42 + 66) * 4) : (tx_st == T_Q) ? 13'((68 + 66) * 4) : 13'((1029 + 66) * 4);
            else if (hold != '0) hold <= hold - 1'b1;
        end
    end
endmodule
