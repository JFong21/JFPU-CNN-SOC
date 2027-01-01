// The quantum simulator's network side on netstack's UDP app interface, port 28950 (qsim/README.md
// "Protocol"; host/qs_host.py speaks it). Numbers big-endian.
//   'L' 0 i(16) cnt 0 + cnt records   instructions i .. i+cnt-1 (cnt 1..32, 44 bytes each)
//   'N' 0 n(16)                       qubit count (1..16): the state to |0...0>, cbits 0
//   'Z'                               the state to |0...0>, cbits 0
//   'R' 0 i(16) n(16) fpg             run instructions i .. i+n-1, fpg video frames between them
//   'H' 0 n(16)                       n shots (1..4096)
//   'X'                               stop a run or shots
//   'E' 0 seed(32)                    the random generator's seed
//   'A' 0 i(16) cnt                   amplitudes -> 'Q' 'A' cnt i(16) E(32) + cnt x (re(32) im(32))
//   'B' 0 i(16) cnt                   shots      -> 'Q' 'B' cnt i(16) + cnt x index(16)
//   'M'                               the sums   -> 'Q' 'M' T(64) M_0(64) .. M_15(64)
//   'Q'                               the counters
// N, Z, R and H are answered with the counters when they are done; L once its instructions are
// in (so a PC sending a long program waits for each before the next: netstack has two receive
// slots, and a long datagram followed by two more at wire speed could lose one); X, E and Q at
// once. While the
// simulator is busy (a run, shots, a reset) everything but Q and X is answered with the counters
// at once (their busy bit set) and not done. Counters: 'Q' 'S' + 16 32-bit words (qs_model.STATS).
// A datagram with an unknown first byte or a wrong length or field is counted (bad), no reply.
//
// One request at a time, from its first byte until its reply is handed to the stack; datagrams that
// come meanwhile are taken and dropped (counted), so the stack is never kept waiting (netstack's
// contract). Commands to the core cross to its 100 MHz clock as a toggle (qs_core).
module qs_udp import qs_pkg::*; (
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
    output logic [15:0]           cmd_i,
    output logic [15:0]           cmd_n,
    output logic [7:0]            cmd_fpg,
    output logic [31:0]           cmd_seed,
    output ins_t                  cmd_ins,
    input  logic                  cmd_a,
    input  logic [35:0]           cmd_q,
    input  logic                  done_t,
    input  logic                  busy,
    input  logic [31:0]           stv [16],   // words 7, 8, 9 are replaced by the three below
    input  logic [TW-1:0]         tot,
    input  logic [TW-1:0]         marg [NQ],
    output logic [31:0]           n_dgram,
    output logic [31:0]           n_bad,
    output logic [31:0]           n_rep
);
    localparam int REC  = 44;
    localparam int LMAX = 32;
    localparam int AMAX = 180;
    typedef enum logic [2:0] {R_FIRST, R_HDR, R_REC, R_EXEC, R_DROP} rst_t;
    typedef enum logic [1:0] {T_STAT, T_AMP, T_SHOT, T_MARG} tk_t;
    rst_t        rs;
    tk_t         tk;
    logic        rq;                       // a request is being served
    logic [7:0]  op;
    logic [10:0] bi, ln;
    logic [7:0]  hb [8];
    logic [7:0]  rb [REC];
    logic [5:0]  ri;
    logic [9:0]  li;                       // the next instruction to load
    logic [31:0] cip, sip;
    logic [15:0] cport, sport;
    logic        cbusy;
    assign cbusy = cmd_t != cmd_a;
    logic        rgo;                      // RX asks TX for the reply (tk says which)
    logic [7:0]  icnt;                     // A / B: items
    logic [15:0] ii;                       // A / B: the first item
    logic        done_q, done_p;           // N, Z, R or H is done: answer it
    logic        ldgo;                     // a whole record is in rb
    logic        tx_done_s, tx_done_r, item_req;
    logic        busy_s;
    always_ff @(posedge clk) busy_s <= busy;

    wire take = m_tvalid && m_tready;
    assign m_tready = !(rs == R_REC && (cbusy || ldgo)) && rs != R_EXEC;

    function automatic logic [31:0] w32(input logic [7:0] a, b, c, d);
        return {a, b, c, d};
    endfunction

    // the record bytes -> an instruction (qs_model.ins_from): an op above 4, a qubit or a cbit above
    // 15 makes it a nop (rather than being cut to 3 or 4 bits: op 9 would have been a gate);
    // coefficients are clamped to +-(2^24 - 1): the low 25 bits alone would turn 2.0 into -2.0, and
    // -2^24 can't be negated in 25 bits (qs_pair negates the imaginary parts)
    localparam logic signed [31:0] CLIM = 32'sd16777215;
    ins_t ins_in;
    always_comb begin
        automatic logic ok = rb[0] <= 8'd4 && rb[1] <= 8'd15 && rb[2] <= 8'd15;
        ins_in.op     = ok ? rb[0][2:0] : I_NOP;
        ins_in.t      = ok ? rb[1][3:0] : 4'd0;
        ins_in.cbit   = ok ? rb[2][3:0] : 4'd0;
        ins_in.cmask  = {rb[4], rb[5]};
        ins_in.cval   = {rb[6], rb[7]};
        ins_in.ccmask = {rb[8], rb[9]};
        ins_in.ccval  = {rb[10], rb[11]};
        for (int k = 0; k < 8; k++) begin
            automatic logic signed [31:0] c = signed'(w32(rb[12 + 4*k], rb[13 + 4*k], rb[14 + 4*k], rb[15 + 4*k]));
            ins_in.u[k] = (c > CLIM) ? CW'(CLIM) : (c < -CLIM) ? CW'(-CLIM) : CW'(c);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; rq <= 1'b0; op <= '0; bi <= '0; ln <= '0; ri <= '0; li <= '0;
            for (int k = 0; k < 8; k++) hb[k] <= '0;
            for (int k = 0; k < REC; k++) rb[k] <= '0;
            cip <= '0; cport <= '0; sip <= '0; sport <= '0;
            cmd_t <= 1'b0; cmd_op <= OP_NONE; cmd_i <= '0; cmd_n <= '0; cmd_fpg <= '0; cmd_seed <= '0;
            cmd_ins <= '0;
            rgo <= 1'b0; tk <= T_STAT; icnt <= '0; ii <= '0; ldgo <= 1'b0;
            n_dgram <= '0; n_bad <= '0;
            done_q <= 1'b0; done_p <= 1'b0;
        end else begin
            done_q <= done_t;
            if (tx_done_s) done_p <= 1'b0;
            if (done_q != done_t) done_p <= 1'b1;
            if (tx_done_r) begin rgo <= 1'b0; rq <= 1'b0; end
            // A / B: the items are asked of the core as TX reaches them
            if (item_req) begin
                cmd_op <= (tk == T_AMP) ? OP_AMP : OP_SHOT; cmd_i <= ii; cmd_t <= !cmd_t; ii <= ii + 1'b1;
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
                    if (bi < 11'd8) hb[bi[2:0]] <= m_tdata;
                    bi <= bi + 1'b1;
                    if (op == "L" && bi == 11'd5) begin
                        // i = hb[2..3], cnt = hb[4]
                        if (busy_s) begin
                            rgo <= 1'b1; tk <= T_STAT;            // busy: the counters, nothing loaded
                            rs <= m_tlast ? R_EXEC : R_DROP;
                        end else if (hb[4] == '0 || hb[4] > 8'(LMAX) || ln != 11'(6 + REC * int'(hb[4])) ||
                                     {1'b0, hb[2], hb[3]} + 17'(hb[4]) > 17'(1 << PA)) begin
                            n_bad <= n_bad + 1'b1; rq <= 1'b0;
                            rs <= m_tlast ? R_FIRST : R_DROP;
                        end else begin
                            li <= 10'({hb[2], hb[3]}); ri <= '0;
                            rs <= R_REC;
                        end
                    end else if (m_tlast) begin
                        if (op == "L") begin n_bad <= n_bad + 1'b1; rq <= 1'b0; rs <= R_FIRST; end  // too short
                        else rs <= R_EXEC;
                    end
                end
                R_REC: if (take) begin
                    rb[ri] <= m_tdata;
                    if (ri == 6'(REC - 1)) begin ri <= '0; ldgo <= 1'b1; end
                    else ri <= ri + 1'b1;
                    if (m_tlast) rs <= R_EXEC;
                end
                R_EXEC: if (!cbusy && !ldgo) begin
                    rs <= R_FIRST;
                    if (op == "L") begin
                        rgo <= 1'b1; tk <= T_STAT;                // (the last record has been taken)
                    end else if (busy_s && op != "Q" && op != "X") begin
                        if (op == "N" || op == "Z" || op == "R" || op == "H" || op == "E" || op == "A" ||
                            op == "B" || op == "M") begin rgo <= 1'b1; tk <= T_STAT; end
                        else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                    end else case (op)
                        "N": if (bi >= 11'd4 && {hb[2], hb[3]} >= 16'd1 && {hb[2], hb[3]} <= 16'(NQ)) begin
                                 cmd_op <= OP_SETN; cmd_n <= {hb[2], hb[3]}; cmd_t <= !cmd_t;
                                 sip <= cip; sport <= cport; rq <= 1'b0;
                             end else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                        "Z": begin cmd_op <= OP_ZERO; cmd_t <= !cmd_t; sip <= cip; sport <= cport; rq <= 1'b0; end
                        "R": if (bi >= 11'd7 && {hb[4], hb[5]} != '0 &&
                                 {1'b0, hb[2], hb[3]} + {1'b0, hb[4], hb[5]} <= 17'(1 << PA)) begin
                                 cmd_op <= OP_RUN; cmd_i <= {hb[2], hb[3]}; cmd_n <= {hb[4], hb[5]};
                                 cmd_fpg <= hb[6]; cmd_t <= !cmd_t;
                                 sip <= cip; sport <= cport; rq <= 1'b0;
                             end else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                        "H": if (bi >= 11'd4 && {hb[2], hb[3]} != '0 && {hb[2], hb[3]} <= 16'(1 << SA)) begin
                                 cmd_op <= OP_SHOTS; cmd_n <= {hb[2], hb[3]}; cmd_t <= !cmd_t;
                                 sip <= cip; sport <= cport; rq <= 1'b0;
                             end else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                        "X": begin cmd_op <= OP_ABORT; cmd_t <= !cmd_t; rgo <= 1'b1; tk <= T_STAT; end
                        "E": if (bi >= 11'd6) begin
                                 cmd_op <= OP_SEED; cmd_seed <= w32(hb[2], hb[3], hb[4], hb[5]); cmd_t <= !cmd_t;
                                 rgo <= 1'b1; tk <= T_STAT;
                             end else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                        "A", "B": if (bi >= 11'd5 && hb[4] != '0 &&
                                      (op == "A" ? (hb[4] <= 8'(AMAX) && {1'b0, hb[2], hb[3]} + 17'(hb[4]) <= 17'h10000) :
                                                   ({1'b0, hb[2], hb[3]} + 17'(hb[4]) <= 17'(1 << SA)))) begin
                                 rgo <= 1'b1; tk <= (op == "A") ? T_AMP : T_SHOT; icnt <= hb[4];
                                 ii <= {hb[2], hb[3]};
                             end else begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                        "M": begin rgo <= 1'b1; tk <= T_MARG; end
                        "Q": begin rgo <= 1'b1; tk <= T_STAT; end
                        default: begin n_bad <= n_bad + 1'b1; rq <= 1'b0; end
                    endcase
                end
                default: if (take && m_tlast) rs <= (rgo && op == "L") ? R_EXEC : R_FIRST;   // R_DROP
            endcase
            // a whole record is in: load it (R_REC holds the next byte until the core has it)
            if (ldgo && !cbusy) begin
                ldgo <= 1'b0;
                cmd_op <= OP_LOAD; cmd_i <= 16'(li); cmd_ins <= ins_in; cmd_t <= !cmd_t;
                li <= li + 1'b1;
            end
        end
    end

    // ---- replies ------------------------------------------------------------------------------
    // T_STAT: 'Q' 'S' + 16 words; T_MARG: 'Q' 'M' + 17 64-bit sums; T_AMP / T_SHOT: a header, then
    // each item (asked of the core as it is reached, s_tvalid low meanwhile). A reply waits until the
    // last one's frame has had its wire time (the stack takes nothing in while it sends).
    typedef enum logic [2:0] {X_IDLE, X_STAT, X_MARG, X_IHDR, X_IREQ, X_IWAIT, X_IREC} xst_t;
    xst_t        xs;
    logic [10:0] tb;
    logic [2:0]  rk;
    logic [7:0]  ileft;
    logic [13:0] hold;
    logic        to_s;
    logic [63:0] iq;                       // the item, as its bytes go out (big-endian)
    logic [31:0] stv_q [16];               // the core's numbers, taken in at 50 MHz first (timing)
    logic [TW-1:0] tot_q, marg_q [NQ];
    always_ff @(posedge clk) begin stv_q <= stv; tot_q <= tot; marg_q <= marg; end
    logic [31:0] sv [16];
    always_comb begin
        for (int k = 0; k < 16; k++) sv[k] = stv_q[k];
        sv[7] = n_dgram; sv[8] = n_bad; sv[9] = n_rep;
    end
    wire fire = s_tvalid && s_tready;
    always_comb begin
        automatic logic [6:0]  o = 7'(tb) - 7'd2;
        automatic logic [31:0] v = sv[4'(o >> 2)];
        automatic logic [7:0]  mo = 8'(tb) - 8'd2;
        automatic logic [63:0] mv = (mo[7:3] == 5'd0) ? 64'(tot_q) : 64'(marg_q[4'(mo[7:3] - 5'd1)]);
        s_tdata = 8'd0;
        s_tlast = 1'b0;
        case (xs)
            X_STAT: begin
                case (tb)
                    11'd0: s_tdata = "Q";
                    11'd1: s_tdata = "S";
                    default: s_tdata = v[8 * (3 - int'(o[1:0])) +: 8];
                endcase
                s_tlast = tb == 11'd65;
            end
            X_MARG: begin
                case (tb)
                    11'd0: s_tdata = "Q";
                    11'd1: s_tdata = "M";
                    default: s_tdata = mv[8 * (7 - int'(mo[2:0])) +: 8];
                endcase
                s_tlast = tb == 11'd137;
            end
            X_IHDR: case (tb[3:0])
                4'd0: s_tdata = "Q";
                4'd1: s_tdata = (tk == T_AMP) ? "A" : "B";
                4'd2: s_tdata = icnt;
                4'd3: s_tdata = hb[2];
                4'd4: s_tdata = hb[3];
                4'd5: s_tdata = stv_q[5][31:24];        // A: E
                4'd6: s_tdata = stv_q[5][23:16];
                4'd7: s_tdata = stv_q[5][15:8];
                default: s_tdata = stv_q[5][7:0];
            endcase
            X_IREC: begin
                s_tdata = iq[63:56];
                s_tlast = ileft == 8'd1 && rk == ((tk == T_AMP) ? 3'd7 : 3'd1);
            end
            default: ;
        endcase
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xs <= X_IDLE; s_tvalid <= 1'b0; s_tuser <= '0; tb <= '0; rk <= '0; hold <= '0; ileft <= '0;
            tx_done_s <= 1'b0; tx_done_r <= 1'b0; item_req <= 1'b0; to_s <= 1'b0; iq <= '0; n_rep <= '0;
        end else begin
            tx_done_s <= 1'b0; tx_done_r <= 1'b0; item_req <= 1'b0;
            if (hold != '0) hold <= hold - 1'b1;
            case (xs)
                X_IDLE: if (hold == '0) begin
                    if (done_p && !tx_done_s) begin
                        xs <= X_STAT; s_tvalid <= 1'b1; tb <= '0; to_s <= 1'b1;
                        s_tuser <= '{sip, sport, PORT};
                    end else if (rgo && !tx_done_r && !cbusy) begin
                        to_s <= 1'b0; tb <= '0; s_tuser <= '{cip, cport, PORT};
                        s_tvalid <= 1'b1; ileft <= icnt;
                        case (tk)
                            T_STAT:  xs <= X_STAT;
                            T_MARG:  xs <= X_MARG;
                            default: xs <= X_IHDR;
                        endcase
                    end
                end
                X_STAT, X_MARG: if (fire) begin
                    tb <= tb + 1'b1;
                    if (s_tlast) begin
                        s_tvalid <= 1'b0; xs <= X_IDLE; n_rep <= n_rep + 1'b1;
                        hold <= (xs == X_STAT) ? 14'((66 + 66) * 4) : 14'((138 + 66) * 4);
                        if (to_s) tx_done_s <= 1'b1; else tx_done_r <= 1'b1;
                    end
                end
                X_IHDR: if (fire) begin
                    tb <= tb + 1'b1;
                    if (tb == ((tk == T_AMP) ? 11'd8 : 11'd4)) begin s_tvalid <= 1'b0; xs <= X_IREQ; end
                end
                X_IREQ: if (!cbusy && !item_req) begin item_req <= 1'b1; xs <= X_IWAIT; end
                X_IWAIT: if (!item_req && !cbusy) begin
                    iq <= (tk == T_AMP) ? {32'(signed'(cmd_q[35:18])), 32'(signed'(cmd_q[17:0]))}
                                        : {cmd_q[15:0], 48'd0};
                    rk <= '0; s_tvalid <= 1'b1; xs <= X_IREC;
                end
                default: if (fire) begin  // X_IREC
                    rk <= rk + 1'b1;
                    iq <= {iq[55:0], 8'd0};
                    if (rk == ((tk == T_AMP) ? 3'd7 : 3'd1)) begin
                        s_tvalid <= 1'b0; ileft <= ileft - 1'b1;
                        if (ileft == 8'd1) begin
                            xs <= X_IDLE; n_rep <= n_rep + 1'b1; tx_done_r <= 1'b1;
                            hold <= (tk == T_AMP) ? 14'((9 + 8 * int'(icnt) + 66) * 4) : 14'((5 + 2 * int'(icnt) + 66) * 4);
                        end else xs <= X_IREQ;
                    end
                end
            endcase
        end
    end
endmodule
