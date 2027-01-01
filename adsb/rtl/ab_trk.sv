// The tracker (ab_model.Tracker): the aircraft table and everything decoded into it.
//
// The table: 64 records (rec_t) in LUT memory, port A for this module (read as it's addressed,
// written at the end of a message), port B for the screen; the addresses and valid bits also in
// flip-flops so a lookup compares all 64 at once. An aircraft is live if heard in the last minute
// (table time = sample index >> 12 of the message, or of the stream for the screen and dumps).
//
// One thing at a time, in this order when several wait: a new map configuration (the trail is
// cleared, every live aircraft's position placed again), an accepted message, a known-address
// question from the engine, a dump read; with none of those, one slot is scrubbed: cleared if
// unheard for GONE_T (2 minutes) by the stream's time. A slot that isn't live acts as an empty
// one everywhere, so when a scrub happens can't be seen; it stops the 24-bit table time of an old
// slot wrapping round to "live" again after 7.95 h. A message:
//   the slot    DF11/17/18: its address's slot if live; else the first not-live slot (the old
//               slot, if any, is freed first), started afresh (created); none free: dropped
//               (full). Others: only a live slot
//   fields      DF0/4/16/20 altitude (the 13-bit code, 25 ft steps), DF5/21 squawk,
//               DF17/18 (DF18 only with CF 0): identification, airborne position (altitude, CPR),
//               velocity (ground speed + track by CORDIC, or heading + airspeed; vertical rate)
//   position    local from the last position if it's under a minute old, else global from an even
//               and an odd frame under 10 s apart; a failed decode is counted; a new position is
//               placed on the map (sx, sy) and its trail dot drawn
// CPR arithmetic is exact integer (ab_model.cpr_global/cpr_local): one serial multiplier for the
// zone angles ((zone x 2^17 + cpr) x ab_recip(ni) >> 20, 36 clocks), NL by counting the 58
// thresholds (58 clocks), small mods by repeated add/subtract.
module ab_trk import ab_pkg::*; (
    input  logic          clk,
    input  logic          rst_n,
    input  cfg_t          cfg,
    input  logic          cfg_upd,           // the map centre/scale changed
    input  logic [TW-1:0] s_now,             // the stream's table time (scrub, map change)
    // accepted messages
    input  logic          m_valid,
    output logic          m_ready,
    input  msg_t          m_msg,
    // known-address questions
    input  logic          lk_req,
    input  logic [23:0]   lk_icao,
    input  logic [TW-1:0] lk_now,
    output logic          lk_ack,
    output logic          lk_known,
    // dump reads (ab_udp): a record and whether it's live at d_now
    input  logic          d_req,
    input  logic [5:0]    d_slot,
    input  logic [TW-1:0] d_now,
    output logic          d_ack,
    output rec_t          d_rec,
    output logic          d_live,
    // the screen's read port
    input  logic [5:0]    rb_addr,
    output rec_t          rb_data,
    output logic [NAC-1:0] valid_o,
    // the trail: a dot, or a clear (the display clears it; busy meanwhile)
    output logic          tw_en,
    output logic [17:0]   tw_addr,
    output logic          t_clr,
    input  logic          t_busy,
    // counters
    output logic [31:0]   n_pos,
    output logic [31:0]   n_cprfail,
    output logic [31:0]   n_created,
    output logic [31:0]   n_full
);
`include "ab_tables.svh"
    // ---- the table ------------------------------------------------------------------------------
    rec_t          mem [NAC];
    logic [23:0]   cam [NAC];
    logic [NAC-1:0] valid;
    logic [5:0]    a_addr;
    logic          wb_en;
    logic [5:0]    wb_addr;
    rec_t          wb_data;
    rec_t          ra;
    assign ra      = mem[a_addr];
    assign rb_data = mem[rb_addr];
    assign valid_o = valid;
    always_ff @(posedge clk) if (wb_en) mem[wb_addr] <= wb_data;

    function automatic logic young(input logic [TW-1:0] now, input logic [TW-1:0] t, input logic [TW-1:0] lim);
        return TW'(now - t) < lim;
    endfunction

    // the address comparison, all 64 at once
    logic [23:0] cam_key;
    logic        cam_hit;
    logic [5:0]  cam_idx;
    always_comb begin
        cam_hit = 1'b0; cam_idx = '0;
        for (int i = NAC - 1; i >= 0; i--) if (valid[i] && cam[i] == cam_key) begin cam_hit = 1'b1; cam_idx = 6'(i); end
    end

    // ---- field decoders ---------------------------------------------------------------------------
    function automatic logic [11:0] alt12(input logic [11:0] a);    // {valid, N}
        if (!a[4]) return 12'd0;
        return {1'b1, a[11:5], a[3:0]};
    endfunction
    function automatic logic [11:0] alt13(input logic [12:0] a);
        if (a[6] || !a[4]) return 12'd0;
        return {1'b1, a[12:7], a[5], a[3:0]};
    endfunction
    function automatic logic [11:0] squawk(input logic [12:0] f);
        // C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4 (f[12] first)
        return {f[7], f[9], f[11], f[1], f[3], f[5], f[8], f[10], f[12], f[0], f[2], f[4]};
    endfunction

    // ---- the serial multiplier: prod = num x recip(ni) (signed x unsigned), then >>> 20 ------------
    logic               zm_go, zm_busy;
    logic signed [24:0] zm_num;
    logic [5:0]         zm_ni;
    logic [35:0]        zm_r;
    logic signed [61:0] zm_acc;
    logic [5:0]         zm_i;
    wire  signed [41:0] zm_out = 42'(zm_acc >>> 20);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin zm_busy <= 1'b0; zm_r <= '0; zm_acc <= '0; zm_i <= '0; end
        else if (zm_go) begin zm_busy <= 1'b1; zm_r <= ab_recip(zm_ni); zm_acc <= '0; zm_i <= '0; end
        else if (zm_busy) begin
            if (zm_r[zm_i]) zm_acc <= zm_acc + (62'(zm_num) <<< zm_i);
            if (zm_i == 6'd35) zm_busy <= 1'b0;
            zm_i <= zm_i + 1'b1;
        end
    end

    // ---- NL by counting thresholds ------------------------------------------------------------------
    logic        nl_go, nl_busy;
    logic [31:0] nl_a;
    logic [5:0]  nl_k, nl_n;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin nl_busy <= 1'b0; nl_k <= '0; nl_n <= '0; end
        else if (nl_go) begin nl_busy <= 1'b1; nl_k <= '0; nl_n <= 6'd59; end
        else if (nl_busy) begin
            if (nl_a >= ab_nlt(nl_k)) nl_n <= nl_n - 1'b1;
            if (nl_k == 6'd57) nl_busy <= 1'b0;
            nl_k <= nl_k + 1'b1;
        end
    end
    function automatic logic [31:0] absang(input logic [31:0] a);
        return a[31] ? 32'(-$signed(a)) : a;
    endfunction

    // ---- the state machine ---------------------------------------------------------------------------
    typedef enum logic [5:0] {
        T_IDLE, T_LK, T_LK2, T_DUMP, T_DUMP2, T_M1, T_M2, T_SCAN, T_UPD, T_ME,
        T_VEL, T_COR, T_COR2, T_POS, T_G1, T_G2, T_G3, T_G4, T_G5, T_G6, T_G7, T_G8, T_G9, T_G10,
        T_L1, T_L2, T_L3, T_L4, T_L5, T_L6, T_MOD, T_PWAIT, T_SCR, T_SCR2, T_WB, T_PLOT,
        T_CFG, T_CFG1, T_CFG2, T_CFG3, T_SCRUB} st_t;
    st_t           st, ret;
    msg_t          m;
    rec_t          w;
    logic [5:0]    idx, scan, scrub;
    logic [TW-1:0] now;
    logic          plot, in_cfg;
    logic [4:0]    df;
    wire  [55:0]   me = m.bits[79:24];           // ME bit k at me[55 - k]
    // CPR working values
    logic          f;
    logic [16:0]   clat, clon;
    logic [31:0]   rle, rlo, rlat;
    logic [5:0]    nle, nlo, ni;
    logic signed [8:0] jj, mm, md;                // a zone count and the mod's operand
    logic [5:0]    mdn;
    // CORDIC
    logic signed [20:0] cx, cy;
    logic [15:0]   cz;
    logic [3:0]    ci;
    logic [1:0]    cfg_pend;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= T_IDLE; ret <= T_IDLE; m <= '0; w <= '0; idx <= '0; scan <= '0; scrub <= '0; now <= '0; plot <= 1'b0; in_cfg <= 1'b0;
            df <= '0; f <= 1'b0; clat <= '0; clon <= '0; rle <= '0; rlo <= '0; rlat <= '0; nle <= '0; nlo <= '0; ni <= '0;
            jj <= '0; mm <= '0; md <= '0; mdn <= '0; cx <= '0; cy <= '0; cz <= '0; ci <= '0; cfg_pend <= '0;
            valid <= '0; for (int i = 0; i < NAC; i++) cam[i] <= '0;
            a_addr <= '0; wb_en <= 1'b0; wb_addr <= '0; wb_data <= '0; cam_key <= '0;
            m_ready <= 1'b0; lk_ack <= 1'b0; lk_known <= 1'b0; d_ack <= 1'b0; d_rec <= '0; d_live <= 1'b0;
            tw_en <= 1'b0; tw_addr <= '0; t_clr <= 1'b0;
            zm_go <= 1'b0; zm_num <= '0; zm_ni <= '0; nl_go <= 1'b0; nl_a <= '0;
            n_pos <= '0; n_cprfail <= '0; n_created <= '0; n_full <= '0;
        end else begin
            m_ready <= 1'b0; lk_ack <= 1'b0; d_ack <= 1'b0; wb_en <= 1'b0; tw_en <= 1'b0; t_clr <= 1'b0;
            zm_go <= 1'b0; nl_go <= 1'b0;
            if (cfg_upd) cfg_pend <= 2'd1;
            case (st)
                T_IDLE: begin
                    if (cfg_pend != 2'd0) begin
                        cfg_pend <= 2'd0; t_clr <= 1'b1; st <= T_CFG;
                    end else if (m_valid && !m_ready) begin
                        m <= m_msg; m_ready <= 1'b1; cam_key <= m_msg.icao;
                        df <= m_msg.bits[111:107]; now <= m_msg.n[TSH +: TW]; st <= T_M1;
                    end else if (lk_req && !lk_ack) begin
                        cam_key <= lk_icao; now <= lk_now; st <= T_LK;
                    end else if (d_req && !d_ack) begin
                        a_addr <= d_slot; now <= d_now; st <= T_DUMP;
                    end else begin
                        a_addr <= scrub; st <= T_SCRUB;
                    end
                end
                // ---- scrub a slot ----
                T_SCRUB: begin
                    if (valid[a_addr] && !young(s_now, ra.last, GONE_T)) valid[a_addr] <= 1'b0;
                    scrub <= scrub + 1'b1; st <= T_IDLE;
                end
                // ---- known? ----
                T_LK: begin a_addr <= cam_idx; st <= T_LK2; lk_known <= cam_hit; end
                T_LK2: begin
                    lk_known <= lk_known && young(now, ra.last, EXP_T);
                    lk_ack <= 1'b1; st <= T_IDLE;
                end
                // ---- a dump read ----
                T_DUMP: begin
                    d_rec <= ra; d_live <= valid[a_addr] && young(now, ra.last, EXP_T); d_ack <= 1'b1; st <= T_DUMP2;
                end
                T_DUMP2: st <= T_IDLE;               // (d_req falls meanwhile)
                // ---- a message ----
                T_M1: begin
                    if (df == 5'd18 && m.bits[106:104] != 3'd0) st <= T_IDLE;
                    else begin a_addr <= cam_idx; idx <= cam_idx; scan <= '0; plot <= 1'b0; st <= T_M2; end
                end
                T_M2: begin
                    automatic logic hit = cam_hit;   // (cam_key unchanged)
                    automatic logic lv  = hit && young(now, ra.last, EXP_T);
                    if (df == 5'd11 || df == 5'd17 || df == 5'd18) begin
                        if (lv) begin w <= ra; st <= T_UPD; end
                        else begin
                            if (hit) valid[cam_idx] <= 1'b0;       // the old slot is free like any other
                            a_addr <= '0; st <= T_SCAN;
                        end
                    end else begin
                        if (lv) begin w <= ra; st <= T_UPD; end
                        else st <= T_IDLE;
                    end
                end
                T_SCAN: begin
                    if (!(valid[a_addr] && young(now, ra.last, EXP_T))) begin
                        idx <= a_addr; w <= '0; w.icao <= m.icao; n_created <= n_created + 1'b1; st <= T_UPD;
                    end else if (a_addr == 6'(NAC - 1)) begin n_full <= n_full + 1'b1; st <= T_IDLE; end
                    else a_addr <= a_addr + 1'b1;
                end
                T_UPD: begin
                    w.last <= now;
                    if (w.msgs != 16'hFFFF) w.msgs <= w.msgs + 1'b1;
                    if (df == 5'd0 || df == 5'd4 || df == 5'd16 || df == 5'd20) begin
                        automatic logic [11:0] a = alt13(m.bits[92:80]);
                        if (a[11]) begin w.alt <= a[10:0]; w.has_alt <= 1'b1; end
                        st <= T_WB;
                    end else if (df == 5'd5 || df == 5'd21) begin
                        w.sq <= squawk(m.bits[92:80]); w.has_sq <= 1'b1; st <= T_WB;
                    end else if (df == 5'd17 || df == 5'd18) st <= T_ME;
                    else st <= T_WB;
                end
                T_ME: begin
                    automatic logic [4:0] tc = me[55:51];
                    if (tc >= 5'd1 && tc <= 5'd4) begin
                        w.call <= me[47:0]; w.has_call <= 1'b1; w.cat <= {tc, me[50:48]}; st <= T_WB;
                    end else if ((tc >= 5'd9 && tc <= 5'd18) || (tc >= 5'd20 && tc <= 5'd22)) begin
                        if (tc <= 5'd18) begin
                            automatic logic [11:0] a = alt12(me[47:36]);
                            if (a[11]) begin w.alt <= a[10:0]; w.has_alt <= 1'b1; end
                        end
                        f <= me[34]; clat <= me[33:17]; clon <= me[16:0];
                        if (me[34]) begin w.olat <= me[33:17]; w.olon <= me[16:0]; w.ot <= now; w.ov <= 1'b1; end
                        else        begin w.elat <= me[33:17]; w.elon <= me[16:0]; w.et <= now; w.ev <= 1'b1; end
                        st <= T_POS;
                    end else if (tc == 5'd19) st <= T_VEL;
                    else st <= T_WB;
                end
                // ---- velocity ----
                T_VEL: begin
                    automatic logic [2:0] sub = me[50:48];
                    automatic logic [9:0] vew = me[41:32], vns = me[30:21], hdg = me[41:32], spd = me[30:21];
                    automatic logic [8:0] vr = me[18:10];
                    if (sub != 3'd0 && sub <= 3'd4 && vr != 9'd0) begin
                        w.vr <= me[19] ? 16'(-$signed({1'b0, 15'(vr - 9'd1) << 6})) : 16'(15'(vr - 9'd1) << 6);
                        w.has_vr <= 1'b1;
                    end
                    if (sub == 3'd1 || sub == 3'd2) begin
                        if (vew != '0 && vns != '0) begin
                            automatic logic signed [20:0] ex = 21'(12'(vew - 10'd1) << (sub == 3'd2 ? 2 : 0)) <<< 4;
                            automatic logic signed [20:0] ny = 21'(12'(vns - 10'd1) << (sub == 3'd2 ? 2 : 0)) <<< 4;
                            if (me[42]) ex = -ex;
                            if (me[31]) ny = -ny;
                            // x = north, y = east; a left half-plane vector turned by half a turn first
                            if (ny < 0) begin cx <= -ny; cy <= -ex; cz <= 16'd32768; end
                            else        begin cx <= ny;  cy <= ex;  cz <= 16'd0; end
                            ci <= '0; st <= T_COR;
                        end else st <= T_WB;
                    end else if (sub == 3'd3 || sub == 3'd4) begin
                        if (me[42]) begin w.trk <= 9'((20'(hdg) * 20'd360) >> 10); w.vflag <= 2'd2; end
                        if (spd != '0) begin w.gs <= 13'(12'(spd - 10'd1) << (sub == 3'd4 ? 2 : 0)); w.vflag <= 2'd2; end
                        st <= T_WB;
                    end else st <= T_WB;
                end
                T_COR: begin
                    if (cy > 0) begin cx <= cx + (cy >>> ci); cy <= cy - (cx >>> ci); cz <= cz + ab_atan(ci); end
                    else        begin cx <= cx - (cy >>> ci); cy <= cy + (cx >>> ci); cz <= cz - ab_atan(ci); end
                    if (ci == 4'd13) st <= T_COR2;
                    ci <= ci + 1'b1;
                end
                T_COR2: begin
                    automatic logic [36:0] g = 37'(cx) * 37'd39797 + 37'(1 << 19);
                    automatic logic [24:0] d = 25'(cz) * 25'd360 + 25'(1 << 15);
                    automatic logic [8:0]  dg = d[24:16];
                    w.gs <= 13'(g >> 20); w.trk <= (dg == 9'd360) ? 9'd0 : dg; w.vflag <= 2'd1;
                    st <= T_WB;
                end
                // ---- position ----
                T_POS: begin
                    if (w.has_pos && young(now, w.pt, LOC_T)) begin
                        // local: a = ref_lat x zl
                        automatic logic signed [39:0] a = $signed(w.lat) * $signed({34'd0, 6'(f ? 6'd59 : 6'd60)});
                        automatic logic signed [34:0] lo = $signed({3'b000, a[31:0]}) - $signed({3'b000, clat, 15'd0}) + 35'sd2147483648;
                        automatic logic signed [8:0] j = 9'(a >>> 32) + 9'(lo >>> 32);
                        zm_num <= 25'($signed({j, 17'd0})) + $signed({8'd0, clat}); zm_ni <= f ? 6'd59 : 6'd60; zm_go <= 1'b1;
                        st <= T_L1;
                    end else if (w.ev && w.ov && young(now, f ? w.et : w.ot, PAIR_T)) begin
                        automatic logic signed [25:0] jn = $signed(26'(w.elat) * 26'd59) - $signed(26'(w.olat) * 26'd60) + 26'sd65536;
                        jj <= 9'(jn >>> 17);
                        st <= T_G1;
                    end else st <= T_WB;
                end
                // global: j mod 60 -> rle
                T_G1: begin md <= jj; mdn <= 6'd60; ret <= T_G2; st <= T_MOD; end
                T_G2: begin zm_num <= 25'($signed({md, 17'd0}) + $signed({9'd0, w.elat})); zm_ni <= 6'd60; zm_go <= 1'b1; st <= T_G3; end
                T_G3: if (!zm_go && !zm_busy) begin rle <= zm_out[31:0]; md <= jj; mdn <= 6'd59; ret <= T_G4; st <= T_MOD; end
                T_G4: begin zm_num <= 25'($signed({md, 17'd0}) + $signed({9'd0, w.olat})); zm_ni <= 6'd59; zm_go <= 1'b1; st <= T_G5; end
                T_G5: if (!zm_go && !zm_busy) begin
                    automatic logic [31:0] r2 = zm_out[31:0];
                    rlo <= r2;
                    if (absang(rle) > 32'h40000000 || absang(r2) > 32'h40000000) begin n_cprfail <= n_cprfail + 1'b1; st <= T_WB; end
                    else begin nl_a <= absang(rle); nl_go <= 1'b1; st <= T_G6; end
                end
                T_G6: if (!nl_go && !nl_busy) begin nle <= nl_n; nl_a <= absang(rlo); nl_go <= 1'b1; st <= T_G7; end
                T_G7: if (!nl_go && !nl_busy) begin
                    nlo <= nl_n;
                    if (nl_n != nle) begin n_cprfail <= n_cprfail + 1'b1; st <= T_WB; end
                    else begin
                        automatic logic signed [24:0] mn = $signed(25'(w.elon) * 25'(nle - 6'd1)) - $signed(25'(w.olon) * 25'(nle)) + 25'sd65536;
                        automatic logic [5:0] n2 = f ? ((nle > 6'd1) ? nle - 6'd1 : 6'd1) : ((nle > 6'd0) ? nle : 6'd1);
                        md <= 9'(mn >>> 17); mdn <= n2; ni <= n2; ret <= T_G8; st <= T_MOD;
                    end
                end
                T_G8: begin zm_num <= 25'($signed({md, 17'd0}) + $signed({9'd0, f ? w.olon : w.elon})); zm_ni <= ni; zm_go <= 1'b1; st <= T_G9; end
                T_G9: if (!zm_go && !zm_busy) begin
                    w.lat <= f ? rlo : rle; w.lon <= zm_out[31:0]; st <= T_G10;
                end
                T_G10: begin w.pt <= now; w.has_pos <= 1'b1; n_pos <= n_pos + 1'b1; st <= T_SCR; end
                // local, continued: rlat, then NL, then the longitude zone
                T_L1: if (!zm_go && !zm_busy) begin
                    if (zm_out > 42'sd1073741824 || zm_out < -42'sd1073741824) begin n_cprfail <= n_cprfail + 1'b1; st <= T_WB; end
                    else begin rlat <= zm_out[31:0]; nl_a <= absang(zm_out[31:0]); nl_go <= 1'b1; st <= T_L2; end
                end
                T_L2: if (!nl_go && !nl_busy) begin
                    automatic logic [5:0] n2 = (nl_n > 6'(f) + 6'd1) ? nl_n - 6'(f) : 6'd1;
                    ni <= n2; st <= T_L3;
                end
                T_L3: begin
                    automatic logic signed [39:0] b = $signed(w.lon) * $signed({34'd0, ni});
                    automatic logic signed [34:0] lo = $signed({3'b000, b[31:0]}) - $signed({3'b000, clon, 15'd0}) + 35'sd2147483648;
                    automatic logic signed [8:0] j = 9'(b >>> 32) + 9'(lo >>> 32);
                    zm_num <= 25'($signed({j, 17'd0})) + $signed({8'd0, clon}); zm_ni <= ni; zm_go <= 1'b1;
                    st <= T_L4;
                end
                T_L4: if (!zm_go && !zm_busy) begin w.lat <= rlat; w.lon <= zm_out[31:0]; st <= T_G10; end
                // md mod mdn (mdn >= 1), by adding or subtracting
                T_MOD: begin
                    if (md < 0) md <= md + 9'(mdn);
                    else if (md >= 9'(mdn)) md <= md - 9'(mdn);
                    else st <= ret;
                end
                // ---- the map position ----
                T_SCR: begin
                    automatic logic signed [31:0] dlat = $signed(w.lat - cfg.lat0);
                    automatic logic signed [31:0] dlon = $signed(w.lon - cfg.lon0);
                    automatic logic signed [38:0] py = 39'(dlat >>> 10) * $signed({23'd0, cfg.ky});
                    automatic logic signed [38:0] px = 39'(dlon >>> 10) * $signed({23'd0, cfg.kx});
                    automatic logic signed [22:0] x = 23'sd224 + 23'(px >>> 16);
                    automatic logic signed [22:0] y = 23'sd240 - 23'(py >>> 16);
                    if (x >= 0 && x < 23'sd448 && y >= 0 && y < 23'sd480) begin
                        w.sx <= 10'(x); w.sy <= 10'(y); w.onmap <= 1'b1; plot <= 1'b1;
                    end else begin
                        w.sx <= '0; w.sy <= '0; w.onmap <= 1'b0;
                    end
                    st <= in_cfg ? T_CFG3 : T_WB;
                end
                T_WB: begin
                    wb_en <= 1'b1; wb_addr <= idx; wb_data <= w;
                    valid[idx] <= 1'b1; cam[idx] <= w.icao;
                    st <= plot ? T_PWAIT : T_IDLE;
                end
                T_PWAIT: if (!t_busy) begin
                    tw_en <= 1'b1; tw_addr <= 18'(w.sy) * 18'd448 + 18'(w.sx); plot <= 1'b0;
                    st <= in_cfg ? T_CFG2 : T_IDLE;
                end
                // ---- a new map: clear the trail, place every position again ----
                T_CFG: begin in_cfg <= 1'b1; a_addr <= '0; st <= T_CFG1; end      // (the clear starts)
                T_CFG1: begin
                    if (valid[a_addr] && ra.has_pos && young(s_now, ra.last, EXP_T)) begin w <= ra; idx <= a_addr; plot <= 1'b0; st <= T_SCR; end
                    else st <= T_CFG2;
                end
                T_CFG3: begin wb_en <= 1'b1; wb_addr <= idx; wb_data <= w; st <= plot ? T_PWAIT : T_CFG2; end
                T_CFG2: begin
                    if (a_addr == 6'(NAC - 1)) begin in_cfg <= 1'b0; st <= T_IDLE; end
                    else begin a_addr <= a_addr + 1'b1; st <= T_CFG1; end
                end
                default: st <= T_IDLE;
            endcase
        end
    end
endmodule
