// The loop engine: one small sequential datapath shared by every channel. Each time a channel
// finishes an epoch it works out, from the six correlator sums,
//
//   PLL error   atan(Qp / Ip)                       (Costas: a data bit's 180-degree flip cancels)
//   FLL error   atan(crs / dot) of this and the last prompt: how far the phase turned in 1 ms
//   DLL error   (|E| - |L|) / (|E| + |L|)           (normalized early-minus-late envelope)
//
// with one 16-step CORDIC (angles and magnitudes), one restoring divider and one multiplier,
// and closes the loops:
//
//   w      += Kp1 * PLL + Kf1 * FLL                 carrier frequency integrator (48 bits)
//   fcw     = w + Kp2 * PLL                         next carrier NCO word
//   fcode   = FCODE0 + (fcw - IF) / 1540 + Kc * DLL  next code NCO word (carrier aided)
//
// Gains come in three sets: pull-in, then tracking after PULL_MS epochs, then (with BIT_EN)
// the bit loop. It also finds the navigation bit edges (a histogram of the 20 positions where
// the prompt's sign changes; the first position to reach SYNC_TH wins) and from then on sums
// the prompt over each 20 ms bit and pushes {channel, epoch count at the bit's end, sum I,
// sum Q} into the record FIFO.
//
// The bit loop: once the bit edges are known, a whole bit can be added up coherently. The
// carrier loop then updates once per bit, with the PLL error of the bit's 20 ms sums and no
// FLL (whose 1 ms error is pure noise on a weak signal), and holds the same NCO word in
// between. 20x the integration time lets it track down to ~24 dB-Hz instead of ~35
// (gps/docs/weak.md). The code loop still updates every epoch.
//
// A channel's new words take effect at the end of its next epoch (gps_chan), so the order and
// time in which channels are served doesn't change any result. An update takes ~125 clocks;
// 12 channels fit in one epoch (2,048 samples) even at one sample per clock, and gps_core
// stops taking samples rather than let a channel reach its next epoch with its last one
// still unserved.
//
// Bit exact with gps/model/gpshw.py engine().
module gps_loop
    import gps_pkg::*;
(
    input  logic               clk,
    input  logic               rst_n,
    // channels
    input  logic [NCH-1:0]     dump_v,
    output logic [NCH-1:0]     dump_take,
    input  logic signed [15:0] d_ie [NCH], d_qe [NCH], d_ip [NCH], d_qp [NCH], d_il [NCH], d_ql [NCH],
    input  logic [15:0]        d_ec [NCH],
    input  logic [NCH-1:0]     d_first,
    input  logic [31:0]        ch_fcw [NCH],
    output logic [NCH-1:0]     nx_we,
    output logic [31:0]        nx_fcw,
    output logic [31:0]        nx_fcode,
    // settings (gps_core CSRs)
    input  logic [31:0]        ifw,
    input  logic signed [17:0] gk [16],      // pull 0..3, track 4..7, bit loop 8..11: KP1 KP2 KF1 KC
    input  logic [4:0]         gs [16],      // matching shifts SP1 SP2 SF1 SC
    input  logic               bit_en,       // use the bit loop after bit sync
    input  logic [15:0]        pull_ms,
    input  logic [7:0]         sync_th,
    input  logic [31:0]        fcode0,
    input  logic signed [17:0] ka,
    // navigation records
    output logic               rec_push,
    output logic [63:0]        rec_data,
    output logic               busy
);
    // ---- per-channel state (distributed RAM: one read, one write per update)
    logic signed [47:0] s_w   [NCH];
    logic signed [15:0] s_ipp [NCH], s_qpp [NCH];
    logic [4:0]         s_msc [NCH], s_bph [NCH], s_nb [NCH];
    logic               s_sync [NCH], s_pulled [NCH];
    logic signed [23:0] s_si [NCH], s_sq [NCH];
    logic signed [15:0] s_eph [NCH];          // bit loop: the last bit's PLL error, held
    logic [7:0]         hist [NCH * 32];          // [k*32 + msc], 20 used

    typedef enum logic [4:0] {
        IDLE, CLR, PRE, PLL, M1, M2, M3, M4, FLL, ENV_E, ENV_L, DIV, G1, G2, G3, G4, G5, G6, WB,
        W_CORDIC, W_DIV, W_MUL
    } st_t;
    st_t st, ret;

    logic [3:0]         k;
    logic signed [15:0] ie, qe, ip, qp, il, ql;
    logic [15:0]        ec;
    logic               first;
    logic signed [31:0] fcw_ch;
    // working copies of the state
    logic signed [47:0] w;
    logic signed [15:0] ipp, qpp;
    logic [4:0]         msc, bph, nb;
    logic               sync, pulled;
    logic signed [23:0] si, sq;
    logic signed [15:0] eph;
    logic               bitmode, boundary;
    // results
    logic signed [15:0] ep, ef, ecd;
    logic signed [35:0] me;
    logic signed [33:0] crs, dot;
    logic signed [31:0] fcw_new;
    logic signed [31:0] aid;
    logic [4:0]         clr_i;

    // ---- shared units
    // CORDIC (vectoring, x >= 0)
    logic               c_go, c_busy;
    logic signed [35:0] cx, cy;
    logic signed [15:0] cz;
    logic [3:0]         ci;
    // divider: q = (num << 14) / den, |num| <= den
    logic               d_go, d_busy, d_neg;
    logic signed [36:0] dr, dden;
    logic [14:0]        dq;
    logic [3:0]         di;
    // multiplier
    logic               m_go, m_v;
    logic signed [33:0] ma;
    logic signed [17:0] mb;
    logic signed [51:0] mp;

    always_ff @(posedge clk) begin
        m_v <= m_go;
        if (m_go) mp <= ma * mb;
    end

    // gain set: picked once per update, in PLL (bitmode is set in PRE, pulled at the load),
    // and held in flops for G1..WB, so the pick doesn't sit in front of the shifts and adds
    logic signed [17:0] kp1, kp2, kf1, kc;
    logic [4:0]         sp1, sp2, sf1, sc;
    always_ff @(posedge clk) begin
        if (st == PLL) begin
            automatic int b = bitmode ? 8 : (pulled ? 4 : 0);
            kp1 <= gk[b];     sp1 <= gs[b];
            kp2 <= gk[b + 1]; sp2 <= gs[b + 1];
            kf1 <= gk[b + 2]; sf1 <= gs[b + 2];
            kc  <= gk[b + 3]; sc  <= gs[b + 3];
        end
    end

    // lowest channel with a dump waiting
    logic [3:0] pick;
    logic       any;
    always_comb begin
        pick = '0;
        any  = 1'b0;
        for (int i = NCH - 1; i >= 0; i--)
            if (dump_v[i]) begin
                pick = 4'(i);
                any  = 1'b1;
            end
    end

    assign busy = (st != IDLE);
    // bitmode and boundary are flops, set in PRE from the loaded state (which doesn't change
    // until WB): straight from msc/bph/nb they were the engine's slowest paths

    function automatic logic signed [35:0] abs16(input logic signed [15:0] v);
        return v < 0 ? -36'(v) : 36'(v);
    endfunction

    logic [7:0]  h_rd, h_new, h_q;     // h_q, h_sy: h_new and its sync test, registered in G6
    logic        h_sy;
    logic        flip;
    assign h_rd  = hist[{k, msc}];
    assign h_new = (h_rd == 8'hFF) ? 8'hFF : h_rd + 8'd1;
    assign flip  = (ip < 0) != (ipp < 0);

    logic signed [63:0] t64;
    logic signed [33:0] dfw;
    always_comb begin
        t64 = (64'(mp) <<< sp2) >>> 16;
        dfw = 34'(fcw_new) - 34'($signed(ifw));
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; ret <= IDLE; k <= '0; dump_take <= '0; nx_we <= '0;
            nx_fcw <= '0; nx_fcode <= '0; rec_push <= 1'b0; rec_data <= '0;
            c_go <= 1'b0; d_go <= 1'b0; m_go <= 1'b0;
            c_busy <= 1'b0; d_busy <= 1'b0; ci <= '0; di <= '0;
            cx <= '0; cy <= '0; cz <= '0; dr <= '0; dden <= '0; dq <= '0; d_neg <= 1'b0;
            ma <= '0; mb <= '0;
            ie <= '0; qe <= '0; ip <= '0; qp <= '0; il <= '0; ql <= '0; ec <= '0; first <= 1'b0;
            fcw_ch <= '0; w <= '0; eph <= '0; ipp <= '0; qpp <= '0; msc <= '0; bph <= '0; nb <= '0;
            sync <= 1'b0; pulled <= 1'b0; si <= '0; sq <= '0;
            ep <= '0; ef <= '0; ecd <= '0; me <= '0; crs <= '0; dot <= '0; fcw_new <= '0;
            aid <= '0; clr_i <= '0; bitmode <= 1'b0; boundary <= 1'b0; h_q <= '0; h_sy <= 1'b0;
        end else begin
            dump_take <= '0;
            nx_we     <= '0;
            rec_push  <= 1'b0;
            m_go      <= 1'b0;

            // ---- CORDIC iterations
            if (c_go) begin
                c_go   <= 1'b0;
                c_busy <= !(cx == 0 && cy == 0);
                ci     <= '0;
                cz     <= '0;
            end else if (c_busy) begin
                if (cy >= 0) begin
                    cx <= cx + (cy >>> ci);
                    cy <= cy - (cx >>> ci);
                    cz <= cz + $signed(cordic_atan(ci));
                end else begin
                    cx <= cx - (cy >>> ci);
                    cy <= cy + (cx >>> ci);
                    cz <= cz - $signed(cordic_atan(ci));
                end
                ci <= ci + 4'd1;
                if (ci == 4'(CORDIC_N - 1)) c_busy <= 1'b0;
            end
            // ---- divider iterations
            if (d_go) begin
                d_go   <= 1'b0;
                d_busy <= (dden != 0);
                dq     <= '0;
                di     <= '0;
            end else if (d_busy) begin
                if (dr >= dden) begin
                    dq <= {dq[13:0], 1'b1};
                    dr <= (dr - dden) <<< 1;
                end else begin
                    dq <= {dq[13:0], 1'b0};
                    dr <= dr <<< 1;
                end
                di <= di + 4'd1;
                if (di == 4'd14) d_busy <= 1'b0;
            end

            case (st)
            IDLE: if (any) begin
                k  <= pick;
                dump_take[pick] <= 1'b1;
                ie <= d_ie[pick]; qe <= d_qe[pick]; ip <= d_ip[pick]; qp <= d_qp[pick];
                il <= d_il[pick]; ql <= d_ql[pick]; ec <= d_ec[pick]; first <= d_first[pick];
                fcw_ch <= ch_fcw[pick];
                if (d_first[pick]) begin
                    // a new start: fresh state, the carrier loop at the start word
                    w <= 48'($signed(ch_fcw[pick])) <<< 16;
                    ipp <= '0; qpp <= '0; msc <= '0; bph <= '0; nb <= '0; sync <= 1'b0;
                    pulled <= 1'b0; si <= '0; sq <= '0; eph <= '0;
                    clr_i <= '0;
                    st <= CLR;
                end else begin
                    w <= s_w[pick]; ipp <= s_ipp[pick]; qpp <= s_qpp[pick]; msc <= s_msc[pick];
                    bph <= s_bph[pick]; nb <= s_nb[pick]; sync <= s_sync[pick];
                    pulled <= s_pulled[pick]; si <= s_si[pick]; sq <= s_sq[pick];
                    eph <= s_eph[pick];
                    st <= PRE;
                end
            end
            CLR: begin
                hist[{k, clr_i}] <= '0;
                clr_i <= clr_i + 5'd1;
                if (clr_i == 5'd19) st <= PRE;
            end
            PRE: begin
                bitmode  <= sync && bit_en;
                boundary <= sync && bit_en && msc == bph && nb == 5'd20;
                st <= PLL;
            end
            PLL: begin
                if (boundary) begin
                    // bit loop: the PLL error of the bit that just ended
                    cx <= si < 0 ? -36'(si) : 36'(si);
                    cy <= si < 0 ? -36'(sq) : 36'(sq);
                end else begin
                    cx <= ip < 0 ? -36'(ip) : 36'(ip);
                    cy <= ip < 0 ? -36'(qp) : 36'(qp);
                end
                c_go <= 1'b1; ret <= M1; st <= W_CORDIC;
            end
            M1: begin
                ep <= (bitmode && !boundary) ? eph : cz;
                ma <= 34'(ipp); mb <= 18'(qp); m_go <= 1'b1; ret <= M2; st <= W_MUL;
            end
            M2: begin
                crs <= 34'(mp);
                ma <= 34'(qpp); mb <= 18'(ip); m_go <= 1'b1; ret <= M3; st <= W_MUL;
            end
            M3: begin
                crs <= crs - 34'(mp);
                ma <= 34'(ipp); mb <= 18'(ip); m_go <= 1'b1; ret <= M4; st <= W_MUL;
            end
            M4: begin
                dot <= 34'(mp);
                ma <= 34'(qpp); mb <= 18'(qp); m_go <= 1'b1; ret <= FLL; st <= W_MUL;
            end
            FLL: begin
                if (first || bitmode) begin
                    cx <= '0; cy <= '0;
                end else if ($signed(dot + 34'(mp)) < 0) begin
                    cx <= -36'($signed(dot + 34'(mp)));
                    cy <= -36'(crs);
                end else begin
                    cx <= 36'($signed(dot + 34'(mp)));
                    cy <= 36'(crs);
                end
                c_go <= 1'b1; ret <= ENV_E; st <= W_CORDIC;
            end
            ENV_E: begin
                ef <= cz;
                cx <= abs16(ie); cy <= 36'(qe);
                c_go <= 1'b1; ret <= ENV_L; st <= W_CORDIC;
            end
            ENV_L: begin
                me <= cx;
                cx <= abs16(il); cy <= 36'(ql);
                c_go <= 1'b1; ret <= DIV; st <= W_CORDIC;
            end
            DIV: begin
                // cx = |L| now
                d_neg <= me < cx;
                dr    <= me < cx ? 37'(cx - me) : 37'(me - cx);
                dden  <= 37'(me) + 37'(cx);
                d_go  <= 1'b1; ret <= G1; st <= W_DIV;
            end
            G1: begin
                ecd <= d_neg ? -16'($signed({1'b0, dq})) : 16'($signed({1'b0, dq}));
                ma <= 34'(ep); mb <= kp1; m_go <= 1'b1; ret <= G2; st <= W_MUL;
            end
            G2: begin
                if (!bitmode || boundary) w <= w + (48'(mp) <<< sp1);
                ma <= 34'(ef); mb <= kf1; m_go <= 1'b1; ret <= G3; st <= W_MUL;
            end
            G3: begin
                if (!bitmode || boundary) w <= w + (48'(mp) <<< sf1);
                ma <= 34'(ep); mb <= kp2; m_go <= 1'b1; ret <= G4; st <= W_MUL;
            end
            G4: begin
                fcw_new <= 32'(w >>> 16) + 32'(t64);
                st <= G5;
            end
            G5: begin
                ma <= dfw; mb <= ka; m_go <= 1'b1; ret <= G6; st <= W_MUL;
            end
            G6: begin
                h_q  <= h_new;
                h_sy <= h_new >= sync_th;
                aid <= 32'(mp >>> 27);
                ma <= 34'(ecd); mb <= kc; m_go <= 1'b1; ret <= WB; st <= W_MUL;
            end
            WB: begin
                // mp = ecd * kc
                nx_we[k] <= 1'b1;
                nx_fcw   <= fcw_new;
                nx_fcode <= fcode0 + aid + 32'(mp >>> sc);
                // bit sync and bit sums
                if (!sync) begin
                    if (pulled && !first && flip) begin
                        hist[{k, msc}] <= h_q;
                        if (h_sy) begin
                            s_sync[k] <= 1'b1;
                            s_bph[k]  <= msc;
                            s_si[k]   <= 24'(ip);
                            s_sq[k]   <= 24'(qp);
                            s_nb[k]   <= 5'd1;
                        end else begin
                            s_sync[k] <= 1'b0; s_bph[k] <= bph; s_si[k] <= si; s_sq[k] <= sq; s_nb[k] <= nb;
                        end
                    end else begin
                        s_sync[k] <= 1'b0; s_bph[k] <= bph; s_si[k] <= si; s_sq[k] <= sq; s_nb[k] <= nb;
                    end
                end else begin
                    s_sync[k] <= 1'b1;
                    s_bph[k]  <= bph;
                    if (msc == bph) begin
                        if (nb == 5'd20) begin
                            rec_push <= 1'b1;
                            rec_data <= {k, ec - 16'd1, si[21:0], sq[21:0]};
                        end
                        s_si[k] <= 24'(ip);
                        s_sq[k] <= 24'(qp);
                        s_nb[k] <= 5'd1;
                    end else begin
                        s_si[k] <= si + 24'(ip);
                        s_sq[k] <= sq + 24'(qp);
                        s_nb[k] <= (nb < 5'd20) ? nb + 5'd1 : nb;
                    end
                end
                s_w[k]   <= w;
                s_eph[k] <= bitmode ? ep : 16'sd0;
                s_ipp[k] <= ip;
                s_qpp[k] <= qp;
                s_msc[k] <= (msc == 5'd19) ? 5'd0 : msc + 5'd1;
                s_pulled[k] <= pulled || (ec >= pull_ms);
                st <= IDLE;
            end
            W_CORDIC: if (!c_go && !c_busy) st <= ret;
            W_DIV:    if (!d_go && !d_busy) st <= ret;
            W_MUL:    if (m_v) st <= ret;
            default: st <= IDLE;
            endcase
        end
    end
endmodule
