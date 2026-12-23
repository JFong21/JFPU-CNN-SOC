// IEEE 1588 (PTP version 2) ordinary clock, slave only, end-to-end delay, over UDP/IPv4: an app
// on the stack's UDP streams that steers ptp_clock to follow a PTP master, such as a PC
// running linuxptp's ptp4l. No CPU: the protocol and the servo are state machines.
// docs/learn/11-ptp.md explains every step; ptp/ptp_model.py is its bit-exact Python twin.
//
// The exchange (two-step master, the usual kind):
//
//     master                         board
//     t1 ── Sync (port 319) ───────► t2   (t2 = the stack's receive stamp, m_tts)
//        ── Follow_Up (320): t1 ───►
//     t4 ◄── Delay_Req (319) ─────── t3   (t3 = the stack's transmit stamp, tx_ts)
//        ── Delay_Resp (320): t4 ──►
//
//   t2 - t1 = offset + delay        t4 - t3 = delay - offset
//   path delay = ((t2 - t1) + (t4 - t3)) / 2, smoothed: mpd += (sample - mpd) / 2^MPD_SH
//   offset     = (t2 - t1) - mpd    after every Sync, then the servo below
// (a one-step master puts t1 in the Sync itself; that works too). All of it goes to the PTP
// multicast group 224.0.1.129; correctionField is honoured in nanoseconds.
//
// The servo is linuxptp's PI servo (pi.c), in fixed point. rate is ptp_clock's correction in
// 2^-32 ns per clock (85.9 per ppb), so the gains below are linuxptp's kp, ki (ppb per ns)
// times 85.9 times 2^16, worked out for the sync interval by ptp/ptp_model.py gains():
//   UNLOCKED  first Sync, or the clock is more than 0.5 s off: jump it to the master's time
//             (step by t1 - t2) and forget every timestamp taken before the jump
//   WAIT1     an offset o1, nothing else
//   WAIT2     FEST Syncs later, an offset o2: the clock drifted (o2 - o1) over FEST intervals,
//             so rate -= KF (o2 - o1), KF = 1 / (FEST x interval); the integral starts there.
//             "FEST Syncs later" is counted in sequenceIds, not in Syncs that got through: if
//             one was lost (or its Follow_Up), the gap is longer than KF assumes, so o2
//             becomes the new o1 and the wait starts again.
//             If |o2| > FIRST_STEP_NS, step by -o2. -> LOCKED
//             (linuxptp uses FEST = 1. Each offset carries up to 20 ns of stamp granularity,
//             so at fast sync rates a longer baseline gives a much better first estimate.
//             linuxptp's first_step_threshold is 20 us; here it is 100 ns, because the jump
//             from UNLOCKED leaves the clock a whole path delay behind (the delay isn't known
//             yet), and slewing that away with the PI gains takes seconds and overshoots)
//   LOCKED    integ -= KI o; rate = integ - KP o (both clamped to +-MAX_RATE).
//             |o| > RELOCK_NS (something broke): back to WAIT1
//
// A master is picked by its first Sync (no best-master election: this clock never becomes a
// master); messages from any other port identity are ignored until MASTER_TIMEOUT clocks
// pass without a Sync from it. A Delay_Req follows every Sync, unless one is still waiting
// for its Delay_Resp and is younger than DREQ_TIMEOUT clocks.
//
// A datagram to STATUS_PORT (any payload) is answered with 48 bytes of status, for
// host/ptp_status.py: see the STATUS layout below.
module ptp_slave #(
    parameter logic [7:0]  DOMAIN         = 8'd0,
    parameter int          KP_Q16         = 3_940_650,     // kp 0.7 at 1 sync/s
    parameter int          KI_Q16         = 1_688_850,     // ki 0.3
    parameter int          KF_Q16         = 5_629_500,     // 1 ppb per ns over 1 s
    parameter int          FEST           = 1,             // Syncs between the two offsets
    parameter int          FIRST_STEP_NS  = 100,           // see WAIT2 above
    parameter int          RELOCK_NS      = 1_000_000,
    parameter int          MAX_RATE       = 42_949_673,    // 500 ppm
    parameter int          MPD_SH         = 3,
    parameter int          PHY_RX_NS      = 0,             // PHY latency wire -> RMII
    parameter int          PHY_TX_NS      = 0,             // PHY latency RMII -> wire
    parameter int          DREQ_TIMEOUT   = 100_000_000,   // 2 s
    parameter int          MASTER_TIMEOUT = 200_000_000,   // 4 s
    parameter logic [15:0] STATUS_PORT    = 16'd1588
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic [47:0]             my_mac,      // the clockIdentity is made from it (EUI-64)
    // received datagrams (ports 319, 320 and STATUS_PORT)
    input  logic                    m_tvalid,
    output logic                    m_tready,
    input  logic [7:0]              m_tdata,
    input  logic                    m_tlast,
    input  net_pkg::udp_rx_meta_t   m_tuser,
    input  logic [79:0]             m_tts,
    // datagrams to send
    output logic                    s_tvalid,
    input  logic                    s_tready,
    output logic [7:0]              s_tdata,
    output logic                    s_tlast,
    output net_pkg::udp_tx_meta_t   s_tuser,
    output logic                    s_tsreq,
    input  logic                    tx_ts_v,
    input  logic [79:0]             tx_ts,
    // the clock
    input  logic [47:0]             now_sec,
    input  logic [31:0]             now_ns,
    output logic signed [31:0]      rate,
    output logic                    step,
    output logic [47:0]             step_sec,
    output logic signed [31:0]      step_ns,
    // status
    output logic [1:0]              servo,       // 0 UNLOCKED, 1 WAIT1, 2 WAIT2, 3 LOCKED
    output logic                    have_master,
    output logic signed [31:0]      offset,      // the last offset the servo saw, ns
    output logic signed [31:0]      mpd,         // mean path delay, ns
    output logic [15:0]             n_sync,      // Syncs from the master with their t1
    output logic [15:0]             n_dreq,      // Delay_Reqs sent
    output logic [15:0]             n_dresp,     // Delay_Resps that matched
    output logic [15:0]             n_step       // clock steps
);
    import net_pkg::*;

    localparam logic [15:0] EVENT_PORT   = 16'd319;
    localparam logic [15:0] GENERAL_PORT = 16'd320;
    localparam logic [31:0] PTP_MCAST    = 32'hE000_0181;     // 224.0.1.129
    localparam logic [3:0]  T_SYNC = 4'h0, T_FU = 4'h8, T_DRESP = 4'h9;
    localparam logic signed [63:0] BILLION = 64'sd1_000_000_000;
    localparam logic signed [63:0] HALF_S  = 64'sd500_000_000;
    localparam logic [1:0] S_UNLOCKED = 2'd0, S_WAIT1 = 2'd1, S_WAIT2 = 2'd2, S_LOCKED = 2'd3;

    logic [79:0] my_port;                // clockIdentity (EUI-64 from the MAC) + port 1
    assign my_port = {my_mac[47:24], 16'hFFFE, my_mac[23:0], 16'd1};

    // ==== receive: catch the fields as the bytes go by =========================================
    logic [10:0] k;                      // byte index in the datagram
    logic [3:0]  r_type;
    logic [3:0]  r_ver;
    logic [7:0]  r_dom;
    logic        r_two;                  // twoStepFlag
    logic [63:0] r_corr;
    logic [79:0] r_src, r_req;           // sourcePortIdentity, requestingPortIdentity
    logic [15:0] r_seq;
    logic [79:0] r_ts;                   // the message's timestamp field
    logic        rx_beat, rx_end, busy;
    assign m_tready = !(busy && m_tlast);    // hold the last byte while the previous message is worked on
    assign rx_beat  = m_tvalid && m_tready;
    assign rx_end   = rx_beat && m_tlast;

    `define PTP_CAP(reg_, off_, nb_) \
        if (k >= 11'(off_) && k < 11'((off_) + (nb_))) reg_ <= {reg_[$bits(reg_)-9:0], m_tdata};
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            k <= '0;
        end else if (rx_beat) begin
            k <= m_tlast ? 11'd0 : k + 11'd1;
        end
    end
    always_ff @(posedge clk) begin
        if (rx_beat) begin
            if (k == 11'd0) r_type <= m_tdata[3:0];
            if (k == 11'd1) r_ver  <= m_tdata[3:0];
            if (k == 11'd4) r_dom  <= m_tdata;
            if (k == 11'd6) r_two  <= m_tdata[1];
            `PTP_CAP(r_corr,  8, 8)
            `PTP_CAP(r_src,  20, 10)
            `PTP_CAP(r_seq,  30, 2)
            `PTP_CAP(r_ts,   34, 10)
            `PTP_CAP(r_req,  44, 10)
        end
    end
    `undef PTP_CAP

    // the whole message is in once rx_end has been: classify it the clock after
    logic        ev;                     // a message ended last clock
    udp_rx_meta_t ev_u;
    logic [79:0] ev_ts;                  // its receive stamp
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) ev <= 1'b0;
        else        ev <= rx_end;
    end
    always_ff @(posedge clk) begin
        if (rx_end) begin ev_u <= m_tuser; ev_ts <= m_tts; end
    end

    logic ptp_ok, from_m, is_sync, is_fu, is_dresp, is_stat;
    assign ptp_ok   = r_ver == 4'd2 && r_dom == DOMAIN && ev_u.len >= 11'd44;
    assign from_m   = have_master && r_src == m_id;
    assign is_sync  = ev && ptp_ok && r_type == T_SYNC && ev_u.dport == EVENT_PORT &&
                      (!have_master || from_m);
    assign is_fu    = ev && ptp_ok && r_type == T_FU && ev_u.dport == GENERAL_PORT && from_m;
    assign is_dresp = ev && ptp_ok && r_type == T_DRESP && ev_u.dport == GENERAL_PORT && from_m &&
                      ev_u.len >= 11'd54;
    assign is_stat  = ev && ev_u.dport == STATUS_PORT;

    // the transmit side's state (its logic is at the end)
    typedef enum logic [1:0] {T_IDLE, T_DREQ_S, T_STAT_S} tst_t;
    tst_t        t;
    logic [5:0]  b;                      // byte being offered
    logic        stat_want, dreq_start, tx_beat;
    // Delay_Reqs handed to the stack whose transmit stamp hasn't come back yet. The stack
    // sends them in order, so a stamp belongs to the newest one only when this is 1: an
    // older one's stamp (sent before a step threw it away) must not become the new t3
    logic [1:0]  ts_due;

    // ==== timestamps: ta - tb in ns, or far (more than about a second apart) ====================
    function automatic logic [64:0] tdiff(input logic [79:0] ta, input logic [79:0] tb);
        logic [47:0] sd;
        logic signed [63:0] nd;
        logic far;
        sd  = ta[79:32] - tb[79:32];
        nd  = $signed({32'd0, ta[31:0]}) - $signed({32'd0, tb[31:0]});
        far = 1'b0;
        if (sd == 48'd1)                     nd = nd + BILLION;
        else if (sd == 48'hFFFF_FFFF_FFFF)   nd = nd - BILLION;
        else if (sd != 48'd0)                far = 1'b1;
        return {far, nd};
    endfunction

    function automatic logic signed [63:0] corr_ns(input logic [63:0] c);    // ns * 2^16 -> ns
        return $signed(c) >>> 16;
    endfunction

    function automatic logic signed [63:0] abs64(input logic signed [63:0] v);
        return v < 0 ? -v : v;
    endfunction

    function automatic logic signed [31:0] clamp_rate(input logic signed [63:0] v);
        if (v > 64'(MAX_RATE))  return 32'(MAX_RATE);
        if (v < -64'(MAX_RATE)) return -32'(MAX_RATE);
        return 32'(v);
    endfunction

    // ==== protocol state ===========================================================================
    logic [79:0]        m_id;            // the master's port identity
    logic [31:0]        m_tmr;           // clocks since its last Sync
    logic               sync_v;          // a two-step Sync waits for its Follow_Up
    logic [15:0]        s_seq;
    logic [79:0]        s_t2;
    logic signed [63:0] s_corr;
    logic               ms_v;            // ms holds a t2 - t1 taken since the last step
    logic signed [63:0] ms;
    logic               dq_out, dq_t3v;  // a Delay_Req is out / its t3 is in
    logic [15:0]        dq_seq;
    logic [79:0]        dq_t3;
    logic [31:0]        dq_tmr;
    logic               mpd_v;
    logic signed [63:0] o1, integ;
    logic [15:0]        o1_seq;          // WAIT2: the sequenceId of o1's Sync

    // the work after a message, a few clocks long
    typedef enum logic [3:0] {
        W_IDLE, W_SYNC, W_MS, W_OFF, W_DLY, W_DLY2, W_F, W_F2, W_I, W_I2, W_P, W_P2
    } wst_t;
    wst_t               w;
    logic [79:0]        w_t1;            // W_SYNC: the master's t1
    logic [15:0]        w_seq;           // W_SYNC: that Sync's sequenceId
    logic [15:0]        gap;             // W_F: Syncs since o1, by sequenceId
    assign gap = w_seq - o1_seq;
    logic signed [63:0] w_c;             // W_SYNC: correction ns for t1; W_DLY: for t4
    logic [64:0]        w_d;             // tdiff result
    logic signed [63:0] o;               // the offset being served
    logic signed [33:0] mul_x;
    logic signed [31:0] mul_k;
    logic signed [65:0] prod;
    logic signed [63:0] prod_s;          // prod / 2^16
    logic               dreq_want;
    assign busy   = w != W_IDLE;
    assign prod_s = 64'(prod >>> 16);

    function automatic logic signed [33:0] sat34(input logic signed [63:0] v);
        if (v > 64'sh1_FFFF_FFFF)  return 34'sh1_FFFF_FFFF;
        if (v < -64'sh2_0000_0000) return -34'sh2_0000_0000;
        return 34'(v);
    endfunction

    // forget everything taken against the old time (the clock just jumped)
    task automatic after_step();
        sync_v <= 1'b0;
        ms_v   <= 1'b0;
        dq_out <= 1'b0;
        n_step <= n_step + 16'd1;
    endtask

    always_ff @(posedge clk) prod <= mul_x * mul_k;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w <= W_IDLE; servo <= S_UNLOCKED; have_master <= 1'b0; m_id <= '0; m_tmr <= '0;
            sync_v <= 1'b0; s_seq <= '0; s_t2 <= '0; s_corr <= '0; ms_v <= 1'b0; ms <= '0;
            dq_out <= 1'b0; dq_t3v <= 1'b0; dq_seq <= '0; dq_t3 <= '0; dq_tmr <= '0;
            mpd_v <= 1'b0; mpd <= '0; o1 <= '0; integ <= '0; o1_seq <= '0; w_seq <= '0; rate <= '0; offset <= '0;
            step <= 1'b0; step_sec <= '0; step_ns <= '0; w_t1 <= '0; w_c <= '0; w_d <= '0;
            o <= '0; mul_x <= '0; mul_k <= '0; dreq_want <= 1'b0;
            n_sync <= '0; n_dreq <= '0; n_dresp <= '0; n_step <= '0;
        end else begin
            step <= 1'b0;
            if (dq_tmr != '0) dq_tmr <= dq_tmr - 32'd1;
            if (have_master) begin
                if (m_tmr == 32'(MASTER_TIMEOUT)) have_master <= 1'b0;
                else                               m_tmr <= m_tmr + 32'd1;
            end
            // (t != T_DREQ_S: while the newest is still being handed over, a stamp that comes
            // back now is an older frame's, which ts_due doesn't count yet)
            if (tx_ts_v && ts_due == 2'd1 && t != T_DREQ_S && dq_out && !dq_t3v) begin
                dq_t3  <= tx_ts;
                dq_t3v <= 1'b1;
            end
            if (dreq_start) begin
                dq_out <= 1'b1;
                dq_t3v <= 1'b0;
                dq_tmr <= 32'(DREQ_TIMEOUT);
                dq_seq <= dq_seq + 16'd1;
                n_dreq <= n_dreq + 16'd1;
                dreq_want <= 1'b0;
            end

            case (w)
                W_IDLE: begin
                    if (is_sync) begin
                        have_master <= 1'b1;
                        m_id  <= r_src;
                        m_tmr <= '0;
                        if (r_two) begin
                            sync_v <= 1'b1;
                            s_seq  <= r_seq;
                            s_t2   <= ev_ts;
                            s_corr <= corr_ns(r_corr);
                        end else begin              // one-step: t1 is in the Sync
                            sync_v <= 1'b0;
                            s_t2   <= ev_ts;
                            w_t1   <= r_ts;
                            w_seq  <= r_seq;
                            w_c    <= corr_ns(r_corr);
                            w      <= W_SYNC;
                        end
                    end else if (is_fu && sync_v && r_seq == s_seq) begin
                        sync_v <= 1'b0;
                        w_t1   <= r_ts;
                        w_seq  <= s_seq;
                        w_c    <= s_corr + corr_ns(r_corr);
                        w      <= W_SYNC;
                    end else if (is_dresp && r_req == my_port && dq_out && dq_t3v &&
                                 r_seq == dq_seq) begin
                        dq_out <= 1'b0;
                        w_d    <= tdiff(r_ts, dq_t3);
                        w_c    <= corr_ns(r_corr);
                        w      <= W_DLY;
                    end
                end

                // ---- after a Sync: t2 - t1 ----------------------------------------------------
                W_SYNC: begin
                    w_d <= tdiff(s_t2, w_t1);
                    w   <= W_MS;
                end
                W_MS: begin
                    n_sync <= n_sync + 16'd1;
                    if (servo == S_UNLOCKED || w_d[64] ||
                        abs64($signed(w_d[63:0]) - w_c - 64'(PHY_RX_NS)) >= HALF_S) begin
                        // jump to the master's time: + (t1 - t2), with |ns| <= 0.5 s
                        logic [47:0] sd;
                        logic signed [63:0] nd;
                        sd = w_t1[79:32] - s_t2[79:32];
                        nd = $signed({32'd0, w_t1[31:0]}) - $signed({32'd0, s_t2[31:0]});
                        if (nd > HALF_S)       begin nd = nd - BILLION; sd = sd + 48'd1; end
                        else if (nd < -HALF_S) begin nd = nd + BILLION; sd = sd - 48'd1; end
                        step     <= 1'b1;
                        step_sec <= sd;
                        step_ns  <= 32'(nd);
                        servo    <= S_WAIT1;
                        after_step();
                        w        <= W_IDLE;
                    end else begin
                        ms   <= $signed(w_d[63:0]) - w_c - 64'(PHY_RX_NS);
                        ms_v <= 1'b1;
                        if (!dq_out || dq_tmr == '0) dreq_want <= 1'b1;
                        w    <= mpd_v ? W_OFF : W_IDLE;
                    end
                end
                W_OFF: begin
                    o      <= ms - 64'(mpd);
                    offset <= 32'(ms - 64'(mpd));
                    w      <= W_F;
                end

                // ---- the servo ----------------------------------------------------------------
                W_F: begin
                    w <= W_IDLE;
                    if (abs64(o) >= HALF_S) begin
                        // too far for a fine step (only after a long outage): start again
                        servo <= S_UNLOCKED;
                    end else case (servo)
                        S_WAIT1: begin o1 <= o; o1_seq <= w_seq; servo <= S_WAIT2; end
                        S_WAIT2: begin
                            if (gap == 16'(FEST)) begin
                                mul_x <= sat34(o - o1); mul_k <= 32'(KF_Q16); w <= W_F2;
                            end else if (gap > 16'(FEST)) begin   // a Sync went missing
                                o1 <= o; o1_seq <= w_seq;
                            end
                        end
                        default: begin                                  // LOCKED
                            if (abs64(o) > 64'(RELOCK_NS)) servo <= S_WAIT1;
                            else begin mul_x <= sat34(o); mul_k <= 32'(KI_Q16); w <= W_I; end
                        end
                    endcase
                end
                W_F2: w <= W_I2;                 // prod is ready the clock after the operands
                W_I2: begin
                    if (servo == S_WAIT2) begin  // the frequency from two offsets
                        integ <= 64'(clamp_rate(64'(rate) - prod_s));
                        rate  <= clamp_rate(64'(rate) - prod_s);
                        servo <= S_LOCKED;
                        if (abs64(o) > 64'(FIRST_STEP_NS)) begin
                            step     <= 1'b1;
                            step_sec <= '0;
                            step_ns  <= 32'(-o);
                            after_step();
                        end
                        w <= W_IDLE;
                    end else begin
                        integ <= 64'(clamp_rate(integ - prod_s));
                        mul_k <= 32'(KP_Q16);
                        w     <= W_P;
                    end
                end
                W_I:  w <= W_I2;
                W_P:  w <= W_P2;
                W_P2: begin
                    rate <= clamp_rate(integ - prod_s);
                    w    <= W_IDLE;
                end

                // ---- after a Delay_Resp: t4 - t3, the path delay ----------------------------------
                W_DLY: begin
                    n_dresp <= n_dresp + 16'd1;
                    w <= W_IDLE;
                    if (!w_d[64] && ms_v) begin
                        o <= ($signed(w_d[63:0]) - w_c - 64'(PHY_TX_NS) + ms) >>> 1;  // a sample
                        w <= W_DLY2;
                    end
                end
                W_DLY2: begin
                    mpd_v <= 1'b1;
                    mpd   <= mpd_v ? 32'(64'(mpd) + ((o - 64'(mpd)) >>> MPD_SH)) : 32'(o);
                    w     <= W_IDLE;
                end
                default: w <= W_IDLE;
            endcase
        end
    end

    // ==== transmit: Delay_Req and status replies ===================================================
    // STATUS (48 bytes, big-endian):
    //   0 version 1 | 1 servo | 2 flags: bit0 have master, bit1 path delay known | 3 0
    //   4 offset ns (s32) | 8 mean path delay ns (s32) | 12 rate (s32, 2^-32 ns per 20 ns)
    //   16 Syncs | 18 Delay_Reqs | 20 Delay_Resps | 22 steps (u16 each)
    //   24 the master's port identity (10) | 34 0 0
    //   36 the board's time when the reply was built: seconds (6) | 42 ns (4) | 46 0 0
    logic [8*48-1:0] snap;               // status, frozen while it's sent
    logic [31:0] st_ip;
    logic [15:0] st_port;
    assign tx_beat    = s_tvalid && s_tready;
    assign s_tvalid   = t != T_IDLE;
    assign s_tlast    = b == 6'((t == T_STAT_S) ? 47 : 43);
    assign s_tsreq    = t == T_DREQ_S;
    assign dreq_start = t == T_IDLE && dreq_want;

    logic [8*44-1:0] dreq_b;
    assign dreq_b = {8'h01, 8'h02, 16'd44, DOMAIN, 8'h00, 16'h0000,     // header
                     64'd0, 32'd0, my_port, dq_seq, 8'h01, 8'h7F,
                     80'd0};                                            // originTimestamp 0
    always_comb begin
        s_tdata = 8'h00;
        if (t == T_DREQ_S)      s_tdata = dreq_b[8 * (6'd43 - b) +: 8];
        else if (t == T_STAT_S) s_tdata = snap[8 * (6'd47 - b) +: 8];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            t <= T_IDLE; b <= '0; stat_want <= 1'b0; snap <= '0; st_ip <= '0; st_port <= '0;
            s_tuser <= '0; ts_due <= '0;
        end else begin
            case ({tx_beat && s_tlast && t == T_DREQ_S, tx_ts_v})
                2'b10:   ts_due <= ts_due + 2'd1;
                2'b01:   ts_due <= ts_due - 2'd1;
                default: ;
            endcase
            if (is_stat && !stat_want) begin
                stat_want <= 1'b1;
                st_ip     <= ev_u.sip;
                st_port   <= ev_u.sport;
            end
            case (t)
                T_IDLE: begin
                    b <= '0;
                    if (dreq_want) begin
                        t       <= T_DREQ_S;
                        s_tuser <= '{dip: PTP_MCAST, dport: EVENT_PORT, sport: EVENT_PORT};
                    end else if (stat_want) begin
                        t         <= T_STAT_S;
                        stat_want <= 1'b0;
                        s_tuser   <= '{dip: st_ip, dport: st_port, sport: STATUS_PORT};
                        snap <= {8'd1, 6'd0, servo, 6'd0, mpd_v, have_master, 8'd0,
                                 offset, mpd, rate, n_sync, n_dreq, n_dresp, n_step,
                                 m_id, 16'd0, now_sec, now_ns, 16'd0};
                    end
                end
                default: if (tx_beat) begin
                    b <= b + 6'd1;
                    if (s_tlast) t <= T_IDLE;
                end
            endcase
        end
    end
endmodule
