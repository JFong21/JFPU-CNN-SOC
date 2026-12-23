// Acoustic modem transmitter: message bytes -> one OFDM frame -> 1-bit audio.
//
// A frame is 5 + S symbols of 640 samples (48.828 kHz, one sample every 2048 clocks):
//   0 preamble (even carriers only, fixed phases, x1.4375 so it has a data symbol's power)
//   1 reference (all 40 carriers, fixed phases)
//   2..4 header: len, mode, CRC-8, 12 zeros, rate 1/2 coded, every coded bit on 4 carriers
//   5..  payload: bytes + CRC-16, scrambled, rate 1/2, every coded bit on rep = 1/2/4/8 carriers
// Each data symbol turns every carrier's phase by 45/135/225/315 degrees from the symbol before
// (differential QPSK), which is all the receiver looks at.
//
// While a symbol plays, the next one is prepared ("prep", ~300 clocks): its info bits go
// through the scrambler/CRC and the K=7 encoder into cb[], the interleaver ROM scatters the
// coded bits' copies over the carriers, and oct_nxt = oct_cur + steps. At the symbol boundary
// oct_cur <= oct_nxt.
//
// Timing inside a sample period (tcnt = clock of the period): tick (tcnt 0) starts the synth
// for sample m of symbol j; it is done by ~45; the modulator takes it at 62; the frame state
// moves on at 100 (so oct_cur never changes under the synth).
//
// Synthesis, once per sample: no IFFT. A 512-point IFFT of 40 carriers is exactly
//     x[n] = sum_k COS[(k n + 64 oct_k) mod 512],   n = (m + 384) mod 512 for sample m of 640
// (the first 128 samples are the last 128 again: the cyclic prefix comes for free). That is 40
// ROM reads and adds, one carrier a clock, then x = sat(sum >>> (7 - vol), +-24575).
//
// Out: a 2nd-order delta-sigma modulator, one step every 64 clocks (1.5625 MHz, 32 steps a
// sample): i1 += x - y; i2 += i1 - y; bit = i2 >= 0; y = bit ? +32768 : -32768. The board's
// audio pin is open drain with a pull-up and a 4th-order low-pass: bit 1 = release, 0 = pull.
module am_tx import am_pkg::*; #(
    parameter COS_INIT = "am_cos.hex",
    parameter PRE_INIT = "am_pre.hex",
    parameter REF_INIT = "am_ref.hex",
    parameter ILV_INIT = "am_ilv.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               mw_en,          // message buffer write port
    input  logic [6:0]         mw_addr,
    input  logic [7:0]         mw_data,
    input  logic               go,             // send len bytes (ignored while busy)
    input  logic [7:0]         len,            // 1..128
    input  logic [1:0]         mode,
    input  logic [1:0]         vol,            // 0 quietest .. 3 loudest (6 dB steps)
    output logic               busy,
    output logic               smp_v,          // x changed (once a sample period)
    output logic signed [15:0] smp,            // the sample the modulator is working on
    output logic               ds_v,           // one modulator step
    output logic               aud             // 1: pin released (high), 0: pulled low
);
    localparam int NC  = AM_NC;
    localparam int NCB = AM_NCB;

    // ---- tables ---------------------------------------------------------------------------
    logic signed [15:0] cos_rom [AM_N];
    logic [2:0]         pre_rom [NC];
    logic [2:0]         ref_rom [NC];
    logic [6:0]         ilv_rom [128];
    initial begin
        $readmemh(COS_INIT, cos_rom);
        $readmemh(PRE_INIT, pre_rom);
        $readmemh(REF_INIT, ref_rom);
        $readmemh(ILV_INIT, ilv_rom);
    end

    // ---- message buffer -------------------------------------------------------------------
    logic [7:0] msg [AM_MAXLEN];
    logic [6:0] mr_addr;
    logic [7:0] mr_q;
    always_ff @(posedge clk) begin
        if (mw_en) msg[mw_addr] <= mw_data;
        mr_q <= msg[mr_addr];
    end

    // ---- sample clock ---------------------------------------------------------------------
    logic [10:0] tcnt;
    logic        tick;                         // start of a sample period
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) tcnt <= '0;
        else        tcnt <= tcnt + 1'b1;
    end
    assign tick = tcnt == '0;

    // ---- frame state ----------------------------------------------------------------------
    logic        play;                         // a frame is going out
    logic [9:0]  m;                            // sample of the symbol, 0..639
    logic [7:0]  j;                            // symbol of the frame (up to 5 + 210)
    logic        pre;                          // the symbol playing is the preamble
    logic        last_pl;                      // the symbol playing is the frame's last
    logic        last_nx;                      // the one prepared is the last
    logic [2:0]  oct_cur [NC];
    logic [2:0]  oct_nxt [NC];
    logic [7:0]  f_len;
    logic [1:0]  f_mode;
    logic [29:0] hdr;
    logic        prep_go;
    logic        prep_done;
    logic [NC-1:0] step_b0, step_b1;
    logic        adv;                          // move to the next sample (the synth is done)
    assign adv  = play && tcnt == 11'd100;
    assign busy = play;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            play <= 1'b0; m <= '0; j <= '0; pre <= 1'b0; last_pl <= 1'b0;
            f_len <= '0; f_mode <= '0; hdr <= '0; prep_go <= 1'b0;
            for (int c = 0; c < NC; c++) begin
                oct_cur[c] <= '0;
                oct_nxt[c] <= '0;
            end
        end else begin
            prep_go <= 1'b0;
            if (!play && go && len != 0 && len <= 8'(AM_MAXLEN)) begin
                play <= 1'b1; m <= '0; j <= '0; pre <= 1'b1; last_pl <= 1'b0;
                f_len <= len; f_mode <= mode;
                hdr <= {12'b0, rev8(crc8_10({mode, len})), mode, len};   // CRC MSB first
                for (int c = 0; c < NC; c++) begin
                    oct_cur[c] <= pre_rom[c];
                    oct_nxt[c] <= ref_rom[c];
                end
                // the frame starts at the next tick (tcnt 0); m counts from there
            end else if (adv) begin
                if (m == 10'(AM_SYM - 1)) begin
                    m <= '0;
                    if (last_pl) begin
                        play <= 1'b0;
                    end else begin
                        j       <= j + 1'b1;
                        pre     <= 1'b0;
                        last_pl <= last_nx;
                        for (int c = 0; c < NC; c++) oct_cur[c] <= oct_nxt[c];
                        prep_go <= !last_nx;              // prepare the symbol after it
                    end
                end else begin
                    m <= m + 1'b1;
                end
            end
            if (prep_done) begin                          // step (b0, b1): 00 01 11 10 -> 1 3 5 7
                for (int c = 0; c < NC; c++)
                    oct_nxt[c] <= oct_cur[c] + {step_b0[c], step_b0[c] ^ step_b1[c], 1'b1};
            end
        end
    end

    // ---- prep: the next symbol's phase steps ----------------------------------------------
    // Info bits: header symbols (j+2 = 2..4) take 10 bits each from hdr; payload symbols take
    // 40/rep: data bits (LSB first) with CRC-16 over them, then the CRC (MSB first), both
    // scrambled (x^7 + x^4 + 1), then zeros. The symbol whose bits reach 8 len + 22 is the last.
    typedef enum logic [2:0] {P_IDLE, P_BIT, P_BITW, P_MAP, P_ADD} pst_t;
    pst_t        pst;
    logic [6:0]  ni;                           // info bits per symbol (40/rep), and its counter
    logic [6:0]  icnt;
    logic [6:0]  nc_cur;                       // coded bits per symbol (80/rep)
    logic [6:0]  q, qm;                        // slot and slot mod nc
    logic [NCB-1:0] cb;
    logic [5:0]  enc;                          // encoder state, newest bit on top
    logic [4:0]  hb;                           // header bit index
    logic [10:0] pb;                           // payload bit index
    logic [15:0] crc;
    logic [6:0]  lfsr;
    logic        in_hdr;
    logic [7:0]  jn;                           // the symbol being prepared

    logic [10:0] nbits_data;                   // 8 len
    assign nbits_data = {f_len, 3'b0};

    // the next info bit (valid in P_BITW, when the message byte has arrived)
    logic u_raw, u_scr, u;
    always_comb begin
        u_raw = 1'b0;
        if (pb < nbits_data)                   u_raw = mr_q[pb[2:0]];
        else if (pb < nbits_data + 11'd16)     u_raw = crc[4'd15 - 4'(pb - nbits_data)];
        u_scr = lfsr[6] ^ lfsr[3];
        if (in_hdr)                            u = hdr[hb];
        else if (pb < nbits_data + 11'd16)     u = u_raw ^ u_scr;
        else                                   u = 1'b0;
    end

    logic [6:0] w7;
    assign w7 = {u, enc};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pst <= P_IDLE; ni <= '0; icnt <= '0; nc_cur <= '0; q <= '0; qm <= '0; cb <= '0;
            enc <= '0; hb <= '0; pb <= '0; crc <= 16'hFFFF; lfsr <= 7'h7F; in_hdr <= 1'b1;
            step_b0 <= '0; step_b1 <= '0; prep_done <= 1'b0; last_nx <= 1'b0; jn <= '0;
            mr_addr <= '0;
        end else begin
            prep_done <= 1'b0;
            if (!play && go) begin             // frame start: reset the bit sources
                enc <= '0; hb <= '0; pb <= '0; crc <= 16'hFFFF; lfsr <= 7'h7F;
                in_hdr <= 1'b1; last_nx <= 1'b0; jn <= 8'd1;
            end
            case (pst)
                P_IDLE: if (prep_go) begin
                    jn     <= jn + 1'b1;
                    in_hdr <= jn + 1'b1 <= 8'd4;
                    if (jn + 1'b1 <= 8'd4) begin
                        ni <= 7'(NCB / AM_HDR_REP / 2); nc_cur <= 7'(NCB / AM_HDR_REP);
                    end else begin
                        ni <= 7'(NCB / rep_of(f_mode) / 2); nc_cur <= 7'(NCB / rep_of(f_mode));
                        if (jn + 1'b1 == 8'd5) enc <= '0;
                    end
                    icnt    <= '0;
                    mr_addr <= pb[9:3];
                    pst     <= P_BIT;
                end
                P_BIT: pst <= P_BITW;            // message byte read in flight
                P_BITW: begin
                    cb[{icnt[5:0], 1'b0}]   <= ^(w7 & 7'(AM_G0));
                    cb[{icnt[5:0], 1'b1}]   <= ^(w7 & 7'(AM_G1));
                    enc <= w7[6:1];
                    if (in_hdr) begin
                        hb <= hb + 1'b1;
                    end else begin
                        if (pb < nbits_data + 11'd16) lfsr <= {lfsr[5:0], lfsr[6] ^ lfsr[3]};
                        if (pb < nbits_data)
                            crc <= (crc[15] ^ u_raw) ? ((crc << 1) ^ 16'h1021) : (crc << 1);
                        pb <= pb + 1'b1;
                    end
                    icnt <= icnt + 1'b1;
                    if (icnt + 1'b1 == ni) begin
                        pst <= P_MAP; q <= '0; qm <= '0;
                        if (!in_hdr && pb + 11'd1 >= nbits_data + 11'd22) last_nx <= 1'b1;
                    end else begin
                        mr_addr <= 7'((pb + 11'd1) >> 3);
                        pst <= P_BIT;
                    end
                end
                P_MAP: begin                      // slot q carries coded bit q mod nc
                    logic [6:0] p;
                    p = ilv_rom[q];
                    if (p[0]) step_b1[p[6:1]] <= cb[qm];
                    else      step_b0[p[6:1]] <= cb[qm];
                    q  <= q + 1'b1;
                    qm <= (qm + 1'b1 == nc_cur) ? '0 : qm + 1'b1;
                    if (q == 7'(NCB - 1)) pst <= P_ADD;
                end
                P_ADD: begin
                    prep_done <= 1'b1;
                    pst <= P_IDLE;
                end
                default: pst <= P_IDLE;
            endcase
        end
    end

    // ---- synthesis: one carrier a clock after each tick ---------------------------------------
    logic [8:0]  n9, s_n, kn;
    logic [5:0]  sc;                           // carrier being issued
    logic        s_on;
    logic [2:0]  sv;                           // pipeline valid: [0] ROM read, [1] value, [2] add
    logic        s_odd1;
    logic signed [15:0] cq;
    logic signed [16:0] v2;
    logic signed [22:0] acc;
    logic signed [15:0] x_next;
    logic        s_play, s_pre;

    assign n9 = 9'(m + 10'd384);

    always_ff @(posedge clk) cq <= cos_rom[9'(kn + {oct_cur[sc], 6'b0})];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sc <= '0; s_on <= 1'b0; s_n <= '0; sv <= '0; kn <= '0; acc <= '0; x_next <= '0; v2 <= '0;
            s_odd1 <= 1'b0; s_play <= 1'b0; s_pre <= 1'b0;
        end else begin
            sv <= {sv[1:0], s_on};
            if (tick) begin
                s_on   <= play;
                s_play <= play;
                s_pre  <= pre;
                sc     <= '0;
                s_n    <= n9;
                kn     <= 9'({n9, 3'b0} + {n9, 2'b0});      // 12 n
                acc    <= '0;
            end else if (s_on) begin
                kn <= kn + s_n;
                sc <= sc + 1'b1;
                if (sc == 6'(NC - 1)) s_on <= 1'b0;
            end
            s_odd1 <= sc[0];
            // sv[0]: cq is carrier's cosine
            if (sv[0]) begin
                logic signed [16:0] cw;
                cw = 17'(cq);
                if (s_pre) v2 <= s_odd1 ? 17'sd0 : cw + (cw >>> 1) - (cw >>> 4);
                else       v2 <= cw;
            end
            if (sv[1]) acc <= acc + 23'(v2);
            if (sv[2:1] == 2'b10) begin              // last add done
                logic signed [22:0] y;
                y = acc >>> (AM_VOL_SH0 - 32'(vol));
                x_next <= y > 23'(AM_OUT_LIM) ? 16'(AM_OUT_LIM) :
                          y < -23'(AM_OUT_LIM) ? -16'(AM_OUT_LIM) : 16'(y);
            end
            if (tick && !play) x_next <= '0;
        end
    end

    // ---- delta-sigma ----------------------------------------------------------------------
    logic signed [AM_DS_W-1:0] i1, i2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            smp <= '0; smp_v <= 1'b0; ds_v <= 1'b0; i1 <= '0; i2 <= '0; aud <= 1'b1;
        end else begin
            smp_v <= tcnt == 11'd62;
            if (tcnt == 11'd62) smp <= x_next;
            ds_v <= tcnt[5:0] == 6'd63;
            if (tcnt[5:0] == 6'd63) begin
                logic signed [AM_DS_W-1:0] y, n1, n2;
                y  = aud ? AM_DS_W'(AM_DS_FS) : -AM_DS_W'(AM_DS_FS);
                n1 = i1 + AM_DS_W'(smp) - y;
                n2 = i2 + n1 - y;
                i1  <= n1;
                i2  <= n2;
                aud <= !n2[AM_DS_W-1];
            end
        end
    end
endmodule
