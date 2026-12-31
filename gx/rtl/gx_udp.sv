// The galaxy simulator's network side on netstack's UDP app interface, port 28940 (gx/README.md
// "Protocol"; host/gx_host.py speaks it). Numbers big-endian. A star record is 28 bytes:
// x y z vx vy vz (32-bit signed; x is 18.14 fixed point), m (16), c (8), 0.
//   'L' 0 i(16) cnt 0 + cnt records     load stars i .. i+cnt-1 (cnt 1..52); no reply
//   'D' 0 i(16) cnt                     read them back -> 'G' 'X' 'D' cnt i(16) + cnt records
//   'N' 0 n(16)                         star count (0..8192; the step count starts again)
//   'C' 0 eps2(32) ks ds k spf          settings
//   'V' 0 yaw pitch zoom trails pu(32) pv(32)   the view
//   'G' / 'P'                           run / pause (answered once between steps)
//   'S' 0 n(16)                         run n steps and stop: answered when they are done
//   'Q'                                 the counters
// Everything but L, D and S is answered with the counters: 'G' 'X' 'S' and 16 32-bit words
// (gx_model.STATS). A datagram with an unknown first byte or the wrong length is counted (bad).
//
// One request at a time, from its first byte until its reply is handed to the stack (or its last
// star loaded); datagrams that come meanwhile are taken and dropped (counted), so the stack is
// never kept waiting on a reply (netstack's contract). The only waits are on the core (a star
// loaded or read back between steps, a pause), which never waits on the network.
// Commands to the core (gx_core) cross to its 100 MHz clock as a toggle: cmd_t flips with the
// fields set, and the core flips cmd_a back when it is done.
module gx_udp import gx_pkg::*; (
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
    output logic                  cmd_t,
    output op_t                   cmd_op,
    output logic [IW-1:0]         cmd_i,
    output logic [15:0]           cmd_n,
    output rec_t                  cmd_rec,
    output cfg_t                  cmd_cfg,
    output view_t                 cmd_view,
    input  logic                  cmd_a,
    input  rec_t                  cmd_q,
    input  logic                  done_t,
    // counters
    input  logic [31:0]           stv [16],    // words 7, 8, 9 are replaced by the three below
    output logic [31:0]           n_dgram,
    output logic [31:0]           n_bad,
    output logic [31:0]           n_rep
);
    localparam int REC  = 28;
    localparam int LMAX = 52;
    typedef enum logic [2:0] {R_FIRST, R_HDR, R_REC, R_EXEC, R_DROP} rst_t;
    typedef enum logic [1:0] {T_IDLE, T_STAT, T_DUMP} tst_t;
    rst_t        rs;
    tst_t        tk;
    logic        rq;                       // a request is being served
    logic [7:0]  op;
    logic [10:0] bi, ln;
    logic [7:0]  hb [14];
    logic [7:0]  rb [REC];
    logic [4:0]  ri;
    logic [IW:0] li;                       // the next star to load
    logic [5:0]  lleft;
    logic [31:0] cip, sip;
    logic [15:0] cport, sport;
    logic        cbusy;
    assign cbusy = cmd_t != cmd_a;
    logic        rgo;                      // RX asks TX for the reply (tk says which)
    logic        tx_free;
    logic [IW:0] di;                       // dump: the star, how many left
    logic [5:0]  dcnt, dleft;
    logic        done_q, done_p;           // an 'S' is done: answer it
    logic        ldgo;                     // a whole star record is in rb
    logic        tx_done_s, tx_done_r, dump_req;

    wire take = m_tvalid && m_tready;
    assign m_tready = !(rs == R_REC && cbusy) && rs != R_EXEC;

    function automatic logic [31:0] w32(input logic [7:0] a, b, c, d);
        return {a, b, c, d};
    endfunction

    // the record bytes -> a star
    rec_t rec_in;
    always_comb begin
        automatic logic [7:0] r [REC];
        for (int k = 0; k < REC; k++) r[k] = rb[k];
        rec_in = '{x: w32(r[0], r[1], r[2], r[3]), y: w32(r[4], r[5], r[6], r[7]), z: w32(r[8], r[9], r[10], r[11]),
                   vx: w32(r[12], r[13], r[14], r[15]), vy: w32(r[16], r[17], r[18], r[19]),
                   vz: w32(r[20], r[21], r[22], r[23]), m: {r[24], r[25]}, c: r[26][1:0]};
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; rq <= 1'b0; op <= '0; bi <= '0; ln <= '0; ri <= '0; li <= '0; lleft <= '0;
            for (int k = 0; k < 14; k++) hb[k] <= '0;
            for (int k = 0; k < REC; k++) rb[k] <= '0;
            cip <= '0; cport <= '0; sip <= '0; sport <= '0;
            cmd_t <= 1'b0; cmd_op <= OP_NONE; cmd_i <= '0; cmd_n <= '0; cmd_rec <= '0;
            cmd_cfg <= CFG_DEF; cmd_view <= VIEW_DEF;
            rgo <= 1'b0; tk <= T_IDLE; dcnt <= '0; ldgo <= 1'b0;
            n_dgram <= '0; n_bad <= '0;
            done_q <= 1'b0; done_p <= 1'b0;
        end else begin
            // an 'S' finished
            done_q <= done_t;
            if (tx_done_s) done_p <= 1'b0;
            if (done_q != done_t) done_p <= 1'b1;   // (after: a done as the last one's reply ends)
            if (tx_done_r) begin rgo <= 1'b0; rq <= 1'b0; end
            // the dump's star requests come from TX
            if (dump_req) begin
                cmd_op <= OP_DUMP; cmd_i <= IW'(di); cmd_t <= !cmd_t;
            end
            case (rs)
                R_FIRST: if (take) begin
                    if (m_tuser.dport != PORT) rs <= m_tlast ? R_FIRST : R_DROP;
                    else if (rq) begin rs <= m_tlast ? R_FIRST : R_DROP; n_bad <= n_bad + 1'b1; end
                    else begin
                        bi <= 11'd1; ln <= m_tuser.len;
                        hb[0] <= m_tdata; op <= m_tdata;
                        cip <= m_tuser.sip; cport <= m_tuser.sport;
                        rq <= 1'b1; n_dgram <= n_dgram + 1'b1;
                        if (!m_tlast) rs <= R_HDR;
                        else if (m_tdata == "L") begin rs <= R_FIRST; rq <= 1'b0; n_bad <= n_bad + 1'b1; end
                        else rs <= R_EXEC;
                    end
                end
                R_HDR: if (take) begin
                    if (bi < 11'd14) hb[bi[3:0]] <= m_tdata;
                    bi <= bi + 1'b1;
                    if (op == "L" && bi == 11'd5) begin
                        // i = hb[2..3], cnt = hb[4]
                        if (hb[4] == '0 || hb[4] > 8'(LMAX) || ln != 11'(6 + REC * int'(hb[4])) ||
                            {1'b0, hb[2], hb[3]} + 17'(hb[4]) > 17'(NMAX)) begin
                            n_bad <= n_bad + 1'b1; rq <= 1'b0;
                            rs <= m_tlast ? R_FIRST : R_DROP;
                        end else begin
                            li <= (IW+1)'({hb[2], hb[3]}); lleft <= 6'(hb[4]); ri <= '0;
                            rs <= R_REC;
                        end
                    end else if (m_tlast) begin
                        if (op == "L") begin n_bad <= n_bad + 1'b1; rq <= 1'b0; rs <= R_FIRST; end  // too short
                        else rs <= R_EXEC;
                    end
                end
                R_REC: if (take) begin
                    rb[ri] <= m_tdata;
                    if (ri == 5'(REC - 1)) begin
                        ri <= '0;
                        rs <= R_REC;
                        ldgo <= 1'b1;
                    end else ri <= ri + 1'b1;
                    if (m_tlast) rs <= R_EXEC;
                end
                R_EXEC: if (!cbusy && !ldgo) begin
                    rs <= R_FIRST;
                    case (op)
                        "L": rq <= 1'b0;   // (the last star's load has been taken)
                        "N": if (bi >= 11'd4 && {hb[2], hb[3]} <= 16'(NMAX)) begin
                                 cmd_op <= OP_SETN; cmd_n <= {hb[2], hb[3]}; cmd_t <= !cmd_t;
                                 rgo <= 1'b1; tk <= T_STAT;
                             end else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                        "C": if (bi >= 11'd10) begin
                                 cmd_op <= OP_CFG; cmd_t <= !cmd_t;
                                 cmd_cfg <= '{eps2: w32(hb[2], hb[3], hb[4], hb[5]), ks: hb[6][5:0], ds: hb[7][5:0],
                                              k: hb[8][2:0], spf: hb[9]};
                                 rgo <= 1'b1; tk <= T_STAT;
                             end else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                        "V": if (bi >= 11'd14) begin
                                 automatic logic [31:0] pu = w32(hb[6], hb[7], hb[8], hb[9]);
                                 automatic logic [31:0] pv = w32(hb[10], hb[11], hb[12], hb[13]);
                                 cmd_op <= OP_VIEW; cmd_t <= !cmd_t;
                                 cmd_view <= '{yaw: hb[2], pitch: hb[3], zoom: hb[4][5:0], trails: hb[5][1:0],
                                               pu: 18'(pu), pv: 18'(pv)};
                                 rgo <= 1'b1; tk <= T_STAT;
                             end else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                        "G": begin cmd_op <= OP_GO; cmd_t <= !cmd_t; rgo <= 1'b1; tk <= T_STAT; end
                        "P": begin cmd_op <= OP_PAUSE; cmd_t <= !cmd_t; rgo <= 1'b1; tk <= T_STAT; end
                        "Q": begin rgo <= 1'b1; tk <= T_STAT; end
                        "S": if (bi >= 11'd4) begin
                                 cmd_op <= OP_STEP; cmd_n <= {hb[2], hb[3]}; cmd_t <= !cmd_t;
                                 sip <= cip; sport <= cport; rq <= 1'b0;
                             end else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                        "D": if (bi >= 11'd5 && hb[4] != '0 && hb[4] <= 8'(LMAX) &&
                                 {1'b0, hb[2], hb[3]} + 17'(hb[4]) <= 17'(NMAX)) begin
                                 rgo <= 1'b1; tk <= T_DUMP; dcnt <= 6'(hb[4]);
                             end else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                        default: begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                    endcase
                end
                default: if (take && m_tlast) rs <= R_FIRST;     // R_DROP
            endcase
            // a whole record is in: load it (R_REC holds the next byte until the core has it)
            if (ldgo && !cbusy) begin
                ldgo <= 1'b0;
                cmd_op <= OP_LOAD; cmd_i <= IW'(li); cmd_rec <= rec_in; cmd_t <= !cmd_t;
                li <= li + 1'b1;
            end
        end
    end

    // ---- replies ------------------------------------------------------------------------------
    // T_STAT: 'G' 'X' 'S' + 16 words; T_DUMP: 'G' 'X' 'D' cnt i(16), then each star (asked of the
    // core as it is reached, s_tvalid low meanwhile). A reply waits until the last one's frame has
    // had its wire time (the stack takes nothing in while it sends).
    typedef enum logic [2:0] {X_IDLE, X_STAT, X_DHDR, X_DREQ, X_DWAIT, X_DREC} xst_t;
    xst_t        xs;
    logic [10:0] tb;
    logic [4:0]  rk;
    logic [12:0] hold;
    logic        to_s;
    rec_t        dq;
    logic [7:0]  dqb [REC];
    always_comb begin
        dqb[0] = dq.x[31:24]; dqb[1] = dq.x[23:16]; dqb[2] = dq.x[15:8]; dqb[3] = dq.x[7:0];
        dqb[4] = dq.y[31:24]; dqb[5] = dq.y[23:16]; dqb[6] = dq.y[15:8]; dqb[7] = dq.y[7:0];
        dqb[8] = dq.z[31:24]; dqb[9] = dq.z[23:16]; dqb[10] = dq.z[15:8]; dqb[11] = dq.z[7:0];
        dqb[12] = dq.vx[31:24]; dqb[13] = dq.vx[23:16]; dqb[14] = dq.vx[15:8]; dqb[15] = dq.vx[7:0];
        dqb[16] = dq.vy[31:24]; dqb[17] = dq.vy[23:16]; dqb[18] = dq.vy[15:8]; dqb[19] = dq.vy[7:0];
        dqb[20] = dq.vz[31:24]; dqb[21] = dq.vz[23:16]; dqb[22] = dq.vz[15:8]; dqb[23] = dq.vz[7:0];
        dqb[24] = dq.m[15:8]; dqb[25] = dq.m[7:0]; dqb[26] = {6'd0, dq.c}; dqb[27] = 8'd0;
    end
    logic [31:0] stv_q [16];               // the core's counters, taken in at 50 MHz first (timing:
    always_ff @(posedge clk) stv_q <= stv; // the 100 -> 50 MHz paths then have no logic)
    logic [31:0] sv [16];
    always_comb begin
        for (int k = 0; k < 16; k++) sv[k] = stv_q[k];
        sv[7] = n_dgram; sv[8] = n_bad; sv[9] = n_rep;
    end
    wire fire = s_tvalid && s_tready;
    assign tx_free = xs == X_IDLE && hold == '0;
    always_comb begin
        automatic logic [6:0]  o = 7'(tb) - 7'd3;
        automatic logic [31:0] v = sv[4'(o >> 2)];
        s_tdata = 8'd0;
        s_tlast = 1'b0;
        case (xs)
            X_STAT: begin
                case (tb)
                    11'd0: s_tdata = "G";
                    11'd1: s_tdata = "X";
                    11'd2: s_tdata = "S";
                    default: s_tdata = v[8 * (3 - int'(o[1:0])) +: 8];
                endcase
                s_tlast = tb == 11'd66;
            end
            X_DHDR: case (tb[2:0])
                3'd0: s_tdata = "G";
                3'd1: s_tdata = "X";
                3'd2: s_tdata = "D";
                3'd3: s_tdata = 8'(dcnt);
                3'd4: s_tdata = 8'(hb[2]);
                default: s_tdata = hb[3];
            endcase
            X_DREC: begin
                s_tdata = dqb[rk];
                s_tlast = rk == 5'(REC - 1) && dleft == 6'd1;
            end
            default: ;
        endcase
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xs <= X_IDLE; s_tvalid <= 1'b0; s_tuser <= '0; tb <= '0; rk <= '0; hold <= '0;
            tx_done_s <= 1'b0; tx_done_r <= 1'b0; dump_req <= 1'b0; to_s <= 1'b0;
            di <= '0; dleft <= '0; dq <= '0; n_rep <= '0;
        end else begin
            tx_done_s <= 1'b0; tx_done_r <= 1'b0; dump_req <= 1'b0;
            if (hold != '0) hold <= hold - 1'b1;
            case (xs)
                X_IDLE: if (hold == '0) begin
                    if (done_p && !tx_done_s) begin
                        xs <= X_STAT; s_tvalid <= 1'b1; tb <= '0; to_s <= 1'b1;
                        s_tuser <= '{sip, sport, PORT};
                    end else if (rgo && !tx_done_r && !cbusy) begin
                        to_s <= 1'b0; tb <= '0; s_tuser <= '{cip, cport, PORT};
                        s_tvalid <= 1'b1;
                        if (tk == T_DUMP) begin
                            xs <= X_DHDR; di <= (IW+1)'({hb[2], hb[3]}); dleft <= dcnt;
                        end else xs <= X_STAT;
                    end
                end
                X_STAT: if (fire) begin
                    tb <= tb + 1'b1;
                    if (s_tlast) begin
                        s_tvalid <= 1'b0; xs <= X_IDLE; hold <= 13'((67 + 66) * 4); n_rep <= n_rep + 1'b1;
                        if (to_s) tx_done_s <= 1'b1; else tx_done_r <= 1'b1;
                    end
                end
                X_DHDR: if (fire) begin
                    tb <= tb + 1'b1;
                    if (tb == 11'd5) begin s_tvalid <= 1'b0; xs <= X_DREQ; end
                end
                X_DREQ: if (!cbusy && !dump_req) begin
                    dump_req <= 1'b1; xs <= X_DWAIT;
                end
                X_DWAIT: if (!dump_req && !cbusy) begin
                    dq <= cmd_q; rk <= '0; s_tvalid <= 1'b1; xs <= X_DREC;
                end
                default: if (fire) begin  // X_DREC
                    rk <= rk + 1'b1;
                    if (rk == 5'(REC - 1)) begin
                        s_tvalid <= 1'b0; di <= di + 1'b1; dleft <= dleft - 1'b1;
                        if (dleft == 6'd1) begin
                            xs <= X_IDLE; hold <= 13'((6 + REC * int'(dcnt) + 66) * 4);
                            n_rep <= n_rep + 1'b1; tx_done_r <= 1'b1;
                        end else xs <= X_DREQ;
                    end
                end
            endcase
        end
    end
endmodule
