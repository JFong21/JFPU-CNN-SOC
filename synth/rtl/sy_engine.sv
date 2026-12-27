// Synth engine: 16 voices computed one after another, once per 48.8 kHz sample, with one shared
// multiplier. Bit exact with symodel.Synth.step (same formulas, same order).
//
// Every `tick` (one clock in 2048):
//   1. switches latched; at most one keyboard event applied (note on: pick a voice; note
//      off / pedal up / panic: one pass over the voices)
//   2. each voice that isn't idle:  oscillator -> filter -> x envelope level -> added to the mix,
//      then its envelope and phases step on. About 20..40 clocks a voice.
//   3. mix >> volume, clamped to +-OUT_LIM -> smp (smp_v pulses)
// That is under 750 of the 2048 clocks: there's room for more voices or more per voice.
//
// The multiplier: operands ma (25-bit) and mb (18-bit) are set in one state; the product goes
// through two registers (the DSP48's M and P registers in Vivado) and is used three states later
// (mp). Back-to-back operand pairs come out back to back.
//
// Oscillators, from the carrier phase ph (32 bits = one cycle) - see symodel.osc:
//   sine      4096-point table, linear interpolation between neighbours (two ROM ports)
//   triangle  |2 ph - 1| folded, no correction (its harmonics fall 12 dB/octave: little aliasing)
//   saw       2 ph - 1, plus a PolyBLEP correction near the wrap (SW15 off): the jump is rounded
//             over one sample on each side. x = d / inc uses a per-note reciprocal from the note
//             ROM, so there's no divider: ((d >> sh) * rcp) >> 17.
//   square,   difference of two corrected saws half (a quarter) of a cycle apart, halved
//   pulse 25%
//   FM 1..3   sin(ph + idx * sin(ph2)), ph2 at ratio x the note; idx follows the envelope level,
//             so the tone gets darker as it dies away.
// Filter (cut != 0): Chamberlin state-variable low-pass, per voice:
//   low += f band;  high = x - low - q band;  band += f high;  y = low
// Envelope: 24-bit level; attack adds a constant; decay/release step 1/2**k of the way to the
// target each sample (exponential), at least 1.
module sy_engine import sy_pkg::*; #(
    parameter NOTE_INIT = "sy_note.hex",
    parameter SINE_INIT = "sy_sine.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               tick,
    input  logic [15:0]        sw,
    input  logic               ev_v,
    input  logic [2:0]         ev_t,
    input  logic [5:0]         ev_k,
    input  logic [6:0]         ev_n,
    output logic signed [15:0] smp,
    output logic               smp_v,
    output logic               clip,
    output logic [SY_NV-1:0]   active,
    output logic               ev_take,      // an event was applied this sample (tb log)
    output logic [7:0]         ev_lost,      // saturating: events overwritten before applied
    output logic [7:0]         overruns      // saturating: ticks that came while still busy
);
    localparam int NV = SY_NV;
    localparam int VB = $clog2(NV);

    // ---- tables -----------------------------------------------------------------------------
    logic [53:0]        nrom [128];
    logic signed [17:0] srom [1 << SY_SIN_LOG2];
    initial begin
        $readmemh(NOTE_INIT, nrom);
        $readmemh(SINE_INIT, srom);
    end
    logic [53:0] nq;
    wire  [31:0] inc = nq[31:0];
    wire  [3:0]  nsh = nq[35:32];
    wire  [17:0] rcp = nq[53:36];

    logic [SY_SIN_LOG2-1:0] sa0, sa1;
    logic signed [17:0]     q0, q1;
    always_ff @(posedge clk) begin
        q0 <= srom[sa0];
        q1 <= srom[sa1];
    end

    // ---- voice state: 16 records, read asynchronously at ix, one write port ----------------
    voice_t       vmem [NV];
    logic [VB-1:0] ix;
    voice_t       rd, w, wd;
    logic         we;
    logic [VB-1:0] wa;
    assign rd = vmem[ix];
    // registered write: a record set up in one state lands at the end of the next
    always_ff @(posedge clk) if (we) vmem[wa] <= wd;
    initial for (int i = 0; i < NV; i++) vmem[i] = '0;   // FPGA: RAM starts at 0 (no reset)

    // ---- the multiplier ---------------------------------------------------------------------
    logic signed [24:0] ma;
    logic signed [17:0] mb;
    logic signed [42:0] mp1, mp;
    always_ff @(posedge clk) begin
        mp1 <= ma * mb;
        mp  <= mp1;
    end

    // ---- helpers ----------------------------------------------------------------------------
    function automatic logic signed [SY_ST_W-1:0] clamp_st(input logic signed [31:0] v);
        localparam int L = (1 << (SY_ST_W - 1)) - 1;
        return v > L ? SY_ST_W'(L) : v < -L ? SY_ST_W'(-L) : SY_ST_W'(v);
    endfunction
    function automatic logic signed [SY_HI_W-1:0] clamp_hi(input logic signed [31:0] v);
        localparam int L = (1 << (SY_HI_W - 1)) - 1;
        return v > L ? SY_HI_W'(L) : v < -L ? SY_HI_W'(-L) : SY_HI_W'(v);
    endfunction
    function automatic logic signed [SY_Y_W-1:0] clamp_y(input logic signed [SY_ST_W-1:0] v);
        localparam int L = (1 << (SY_Y_W - 1)) - 1;
        return v > SY_ST_W'(L) ? SY_Y_W'(L) : v < -SY_ST_W'(L) ? SY_Y_W'(-L) : SY_Y_W'(v);
    endfunction

    // ---- state ------------------------------------------------------------------------------
    typedef enum logic [5:0] {
        S_IDLE, S_EV, S_SCAN, S_PICK, S_ON, S_APPLY, S_EVDONE,
        S_LOAD, S_PREP, S_GOTX, S_OSC2, S_OSC3,
        S_SIN0, S_SIN1, S_SIN2, S_SIN3, S_SIN3W, S_SIN4,
        S_SAW0, S_SAW1, S_SAW2, S_SAW2W, S_SAW3, S_SAW4, S_SAW4W, S_SAW5,
        S_FM0, S_FM1, S_FM1W, S_FM2, S_FM3, S_FM4, S_FM5, S_FM5W, S_FM6,
        S_F0, S_F1, S_F1W, S_F2, S_F3, S_F4, S_F4W, S_F5, S_F6, S_F7, S_F8, S_F8W, S_F9,
        S_O0, S_O1, S_O1W, S_O2, S_STORE, S_NEXT, S_MIX
    } state_t;
    state_t st, ret;

    // latched switches (symodel.decode_sw)
    logic [2:0]  c_wave;
    logic [1:0]  c_env, c_vol;
    logic [17:0] c_cut, c_q;
    logic        c_fenv, c_aa;
    wire  [1:0]  fmj = 2'(c_wave - 3'd5);

    // pending event (one-entry mailbox) and the one being applied
    logic       pend;
    logic [2:0] pt, et;
    logic [5:0] pk, ek;
    logic [6:0] pn, en;
    logic       pedal;

    // note-on voice search
    logic          f_m, f_i, f_r;
    logic [VB-1:0] v_m, v_i, v_r, v_a;
    logic [23:0]   l_r, l_a;

    // per-voice working values
    logic [15:0]               lvl16;
    logic [31:0]               sp, inc2, d;
    logic signed [17:0]        sres, s1, x, nv;
    logic                      sgn;
    logic [15:0]               sfr;
    logic [17:0]               idx, f;
    logic signed [SY_ST_W-1:0] lown;
    logic signed [SY_HI_W-1:0] high;
    logic signed [SY_Y_W-1:0]  y;
    logic signed [24:0]        acc;
    // envelope pre-computation (S_O1)
    logic [23:0] e_t, e_r;
    logic [24:0] e_a;
    logic        e_gt, e_lt;

    // combinational pieces
    wire [31:0]        nd    = -sp;
    wire               lt    = sp < inc;
    wire               nlt   = nd < inc;
    wire signed [17:0] naive = $signed({1'b0, sp[31:15]}) - 18'sd65536;
    wire [16:0]        xv    = (mp[34:17] > 18'(SY_ONE)) ? 17'(SY_ONE) : mp[33:17];
    wire [16:0]        u     = 17'(SY_ONE) - xv;
    wire [23:0]        sus   = SY_ENV_SUS[c_env];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; ret <= S_IDLE; ix <= '0; we <= 1'b0; wa <= '0; wd <= '0; w <= '0; nq <= '0;
            sa0 <= '0; sa1 <= '0; ma <= '0; mb <= '0;
            c_wave <= '0; c_env <= '0; c_vol <= '0; c_cut <= '0; c_q <= '0; c_fenv <= 1'b0;
            c_aa <= 1'b1;
            pend <= 1'b0; pt <= '0; pk <= '0; pn <= '0; et <= '0; ek <= '0; en <= '0;
            pedal <= 1'b0;
            f_m <= 1'b0; f_i <= 1'b0; f_r <= 1'b0; v_m <= '0; v_i <= '0; v_r <= '0; v_a <= '0;
            l_r <= '0; l_a <= '0;
            lvl16 <= '0; sp <= '0; inc2 <= '0; d <= '0; sres <= '0; s1 <= '0; x <= '0;
            nv <= '0; sgn <= 1'b0; sfr <= '0; idx <= '0; f <= '0; lown <= '0;
            high <= '0; y <= '0; acc <= '0;
            e_t <= '0; e_r <= '0; e_a <= '0; e_gt <= 1'b0; e_lt <= 1'b0;
            smp <= '0; smp_v <= 1'b0; clip <= 1'b0; ev_take <= 1'b0;
            ev_lost <= '0; overruns <= '0;
        end else begin
            we      <= 1'b0;
            smp_v   <= 1'b0;
            clip    <= 1'b0;
            ev_take <= 1'b0;

            if (ev_v) begin
                if (pend && ev_lost != 8'hFF) ev_lost <= ev_lost + 8'd1;
                pend <= 1'b1; pt <= ev_t; pk <= ev_k; pn <= ev_n;
            end
            if (tick && st != S_IDLE && overruns != 8'hFF) overruns <= overruns + 8'd1;

            case (st)
            S_IDLE: if (tick) begin
                c_wave <= sw[2:0];
                c_env  <= sw[4:3];
                c_cut  <= SY_FCUT[sw[8:5]];
                c_q    <= SY_QTAB[sw[10:9]];
                c_fenv <= sw[11];
                c_vol  <= sw[13:12];
                c_aa   <= !sw[15];
                ix     <= '0;
                acc    <= '0;
                if (pend && !ev_v) begin
                    pend <= 1'b0; et <= pt; ek <= pk; en <= pn;
                    ev_take <= 1'b1;
                    st <= S_EV;
                end else begin
                    st <= S_LOAD;
                end
            end

            // ---- events -------------------------------------------------------------------
            S_EV: begin
                f_m <= 1'b0; f_i <= 1'b0; f_r <= 1'b0;
                case (et)
                    EV_ON:    st <= S_SCAN;
                    EV_PDOWN: begin pedal <= 1'b1; st <= S_LOAD; end
                    EV_PUP, EV_PANIC: begin pedal <= 1'b0; st <= S_APPLY; end
                    EV_OFF:   st <= S_APPLY;
                    default:  st <= S_LOAD;
                endcase
            end
            S_SCAN: begin
                if (!f_m && rd.stage != ST_IDLE && rd.key == ek) begin f_m <= 1'b1; v_m <= ix; end
                if (!f_i && rd.stage == ST_IDLE) begin f_i <= 1'b1; v_i <= ix; end
                if (rd.stage == ST_REL && (!f_r || rd.lvl < l_r)) begin
                    f_r <= 1'b1; v_r <= ix; l_r <= rd.lvl;
                end
                if (ix == 0 || rd.lvl < l_a) begin v_a <= ix; l_a <= rd.lvl; end
                if (ix == VB'(NV - 1)) st <= S_PICK;
                else ix <= ix + 1'b1;
            end
            S_PICK: begin
                ix <= f_m ? v_m : f_i ? v_i : f_r ? v_r : v_a;
                st <= S_ON;
            end
            S_ON: begin
                wd <= rd;
                wd.key <= ek; wd.note <= en; wd.ped <= 1'b0; wd.stage <= ST_ATT;
                if (rd.stage == ST_IDLE) begin wd.low <= '0; wd.band <= '0; end
                we <= 1'b1;
                wa <= ix;
                st <= S_EVDONE;
            end
            S_APPLY: begin
                voice_t n;
                n = rd;
                case (et)
                    EV_OFF:
                        if (rd.key == ek && (rd.stage == ST_ATT || rd.stage == ST_DEC) && !rd.ped) begin
                            if (pedal) n.ped = 1'b1;
                            else       n.stage = ST_REL;
                        end
                    EV_PUP:
                        if (rd.ped) begin
                            n.ped = 1'b0;
                            if (rd.stage != ST_IDLE) n.stage = ST_REL;
                        end
                    default: begin        // panic
                        n.ped = 1'b0;
                        if (rd.stage != ST_IDLE) n.stage = ST_REL;
                    end
                endcase
                wd <= n;
                we <= 1'b1;
                wa <= ix;
                if (ix == VB'(NV - 1)) st <= S_EVDONE;
                else ix <= ix + 1'b1;
            end
            S_EVDONE: begin               // the last record lands; then the voices from 0
                ix <= '0;
                st <= S_LOAD;
            end

            // ---- one voice ----------------------------------------------------------------
            S_LOAD: begin
                w     <= rd;
                nq    <= nrom[rd.note];
                lvl16 <= rd.lvl[23:8];
                st    <= rd.stage == ST_IDLE ? S_NEXT : S_PREP;
            end
            S_PREP: begin
                sp <= w.ph;
                case (c_wave)
                    W_SINE: begin ret <= S_GOTX; st <= S_SIN0; end
                    W_TRI: begin
                        logic signed [18:0] tt;
                        tt = $signed({1'b0, w.ph[31:14]}) - 19'sd131072;
                        x  <= 18'(tt < 0 ? -tt : tt) - 18'sd65536;
                        st <= S_F0;
                    end
                    W_SAW: begin ret <= S_GOTX; st <= S_SAW0; end
                    W_SQR, W_PUL: begin ret <= S_OSC2; st <= S_SAW0; end
                    default: st <= S_FM0;
                endcase
            end
            S_GOTX: begin x <= sres; st <= S_F0; end
            S_OSC2: begin
                s1  <= sres;
                sp  <= w.ph + (c_wave == W_SQR ? 32'h8000_0000 : 32'h4000_0000);
                ret <= S_OSC3;
                st  <= S_SAW0;
            end
            S_OSC3: begin x <= (s1 - sres) >>> 1; st <= S_F0; end

            // sine of sp, interpolated -> sres
            S_SIN0: begin
                sa0 <= sp[31:20];
                sa1 <= sp[31:20] + 1'b1;
                sfr <= sp[19:4];
                st  <= S_SIN1;
            end
            S_SIN1: st <= S_SIN2;
            S_SIN2: begin ma <= 25'(q1) - 25'(q0); mb <= $signed({2'b00, sfr}); st <= S_SIN3; end
            S_SIN3: st <= S_SIN3W;
            S_SIN3W: st <= S_SIN4;
            S_SIN4: begin sres <= q0 + 18'(mp >>> 16); st <= ret; end

            // saw at sp (PolyBLEP unless SW15) -> sres
            S_SAW0: begin
                if (!c_aa || (!lt && !nlt)) begin
                    sres <= naive;
                    st   <= ret;
                end else begin
                    d   <= lt ? sp : nd;
                    sgn <= lt;
                    nv  <= naive;
                    st  <= S_SAW1;
                end
            end
            S_SAW1: begin ma <= $signed({7'b0, rcp}); mb <= $signed({1'b0, 17'(d >> nsh)}); st <= S_SAW2; end
            S_SAW2: st <= S_SAW2W;
            S_SAW2W: st <= S_SAW3;
            S_SAW3: begin ma <= $signed({8'b0, u}); mb <= $signed({1'b0, u}); st <= S_SAW4; end
            S_SAW4: st <= S_SAW4W;
            S_SAW4W: st <= S_SAW5;
            S_SAW5: begin
                sres <= sgn ? nv + 18'(mp[32:16]) : nv - 18'(mp[32:16]);
                st   <= ret;
            end

            // two-operator FM
            S_FM0: begin ma <= 25'(inc >> SY_FM_INC_SH); mb <= $signed({6'b0, SY_FM_RATIO[fmj]}); st <= S_FM1; end
            S_FM1: begin ma <= $signed({9'b0, lvl16}); mb <= $signed(SY_FM_INDEX[fmj]); st <= S_FM1W; end
            S_FM1W: st <= S_FM2;
            S_FM2: begin inc2 <= mp[31:0]; st <= S_FM3; end
            S_FM3: begin
                idx <= 18'(mp >>> 16);
                sp  <= w.ph2;
                ret <= S_FM4;
                st  <= S_SIN0;
            end
            S_FM4: begin ma <= 25'(sres); mb <= $signed(idx); st <= S_FM5; end
            S_FM5: st <= S_FM5W;
            S_FM5W: st <= S_FM6;
            S_FM6: begin sp <= w.ph + mp[31:0]; ret <= S_GOTX; st <= S_SIN0; end

            // filter
            S_F0: begin
                if (c_cut == 0) begin
                    y  <= SY_Y_W'(x);
                    st <= S_O0;
                end else if (c_fenv) begin
                    ma <= $signed({9'b0, lvl16}); mb <= $signed(18'(SY_FENV));
                    st <= S_F1;
                end else begin
                    f  <= c_cut > 18'(SY_F_MAX) ? 18'(SY_F_MAX) : c_cut;
                    st <= S_F3;
                end
            end
            S_F1: st <= S_F1W;
            S_F1W: st <= S_F2;
            S_F2: begin
                logic [18:0] fs;
                fs = 19'(c_cut) + 19'(mp >>> 16);
                f  <= fs > 19'(SY_F_MAX) ? 18'(SY_F_MAX) : 18'(fs);
                st <= S_F3;
            end
            S_F3: begin ma <= 25'(w.band); mb <= $signed(f); st <= S_F4; end
            S_F4: begin ma <= 25'(w.band); mb <= $signed(c_q); st <= S_F4W; end
            S_F4W: st <= S_F5;
            S_F5: begin lown <= clamp_st(32'(w.low) + 32'(mp >>> 16)); st <= S_F6; end
            S_F6: begin
                high <= clamp_hi(32'(x) - 32'(lown) - 32'(mp >>> 16));
                st   <= S_F7;
            end
            S_F7: begin ma <= 25'(high); mb <= $signed(f); st <= S_F8; end
            S_F8: st <= S_F8W;
            S_F8W: st <= S_F9;
            S_F9: begin
                w.band <= clamp_st(32'(w.band) + 32'(mp >>> 16));
                w.low  <= lown;
                y      <= clamp_y(lown);
                st     <= S_O0;
            end

            // level, mix, envelope, phases
            S_O0: begin ma <= 25'(y); mb <= $signed({2'b0, lvl16}); st <= S_O1; end
            S_O1: begin
                e_gt <= w.lvl > sus;
                e_lt <= w.lvl < sus;
                e_t  <= (w.lvl > sus ? w.lvl - sus : sus - w.lvl) >> SY_ENV_KD[c_env];
                e_r  <= w.lvl >> SY_ENV_KR[c_env];
                e_a  <= 25'(w.lvl) + 25'(SY_ENV_AR[c_env]);
                st   <= S_O1W;
            end
            S_O1W: st <= S_O2;
            S_O2: begin
                logic [23:0] L;
                logic [1:0]  s;
                acc <= acc + 25'(mp >>> 16);
                L = w.lvl;
                s = w.stage;
                case (w.stage)
                    ST_ATT: if (e_a >= 25'(SY_L_MAX)) begin L = 24'(SY_L_MAX); s = ST_DEC; end
                            else L = e_a[23:0];
                    ST_DEC: begin
                        if (e_gt)      L = w.lvl - e_t - 24'd1;
                        else if (e_lt) L = w.lvl + e_t + 24'd1;
                        if (sus == 0 && L < 24'(SY_IDLE_TH)) begin L = '0; s = ST_IDLE; end
                    end
                    ST_REL: begin
                        L = w.lvl - e_r - 24'(w.lvl != 0);
                        if (L < 24'(SY_IDLE_TH)) begin L = '0; s = ST_IDLE; end
                    end
                    default: ;
                endcase
                w.lvl   <= L;
                w.stage <= s;
                if (s == ST_IDLE) w.ped <= 1'b0;
                w.ph    <= w.ph + inc;
                if (c_wave >= 3'd5) w.ph2 <= w.ph2 + inc2;
                st <= S_STORE;
            end
            S_STORE: begin
                wd <= w;
                we <= 1'b1;
                wa <= ix;
                st <= S_NEXT;             // the record lands while S_NEXT moves on
            end
            S_NEXT: begin
                if (ix == VB'(NV - 1)) st <= S_MIX;
                else begin ix <= ix + 1'b1; st <= S_LOAD; end
            end
            S_MIX: begin
                logic signed [24:0] s;
                s = acc >>> SY_VOL_SH[c_vol];
                if (s > 25'(SY_OUT_LIM) || s < -25'(SY_OUT_LIM)) clip <= 1'b1;
                smp   <= s > 25'(SY_OUT_LIM) ? 16'(SY_OUT_LIM) :
                         s < -25'(SY_OUT_LIM) ? -16'(SY_OUT_LIM) : 16'(s);
                smp_v <= 1'b1;
                st    <= S_IDLE;
            end
            default: st <= S_IDLE;
            endcase
        end
    end

    // which voices sound (LEDs): kept beside the records so they can stay in LUT RAM
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)  active <= '0;
        else if (we) active[wa] <= wd.stage != ST_IDLE;
    end
endmodule
