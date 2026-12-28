// Sound (APU), FF10-FF3F, from Pan Docs ("Audio", "Audio Registers", "Audio details").
//
//   ch1 pulse + frequency sweep, ch2 pulse, ch3 32-sample 4-bit wave, ch4 noise (LFSR)
//   frame sequencer: 512 Hz from DIV (apu_step), steps 0..7: length at 0 2 4 6, sweep at 2 6,
//   envelope at 7
//   pulse timer: (2048 - f) * 4 T-cycles per duty step; wave: (2048 - f) * 2 per sample;
//   noise: divisor (8, 16, 32 .. 112) << shift T-cycles per LFSR step
//   each channel's DAC: digital 0..15 -> signed 2d - 15 (0 when the DAC is off), panned by
//   NR51 and scaled by NR50 volume + 1: l, r in -480..480; mono = l + r.
// Register writes at mce; reads give the documented read-back masks (unused bits 1).
// Not modelled: the length "extra clock" when enabling length in the first half of a step,
// zombie-mode envelope writes, the sweep negate-then-clear quirk, wave RAM reads while ch3 plays.
module gb_apu (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        ce,
    input  logic        mce,
    input  logic        apu_step,
    input  logic        we,               // at mce
    input  logic [5:0]  wa,               // FF10 + wa
    input  logic [7:0]  wd,
    input  logic [5:0]  ra,
    output logic [7:0]  rq,
    output logic signed [9:0]  l,
    output logic signed [9:0]  r,
    output logic signed [10:0] mono,
    output logic [3:0]  ch_on
);
    logic power;
    logic [2:0] fs;                       // frame sequencer step
    logic [7:0] nr50, nr51;

    // channel 1/2 (pulse)
    logic [2:0]  sw_per, sw_sh, sw_tmr;
    logic        sw_neg, sw_en;
    logic [10:0] sw_shadow;
    logic [1:0]  duty   [2];
    logic [6:0]  len    [2];              // 64 - remaining... kept as remaining count
    logic        len_en [2];
    logic [7:0]  env    [2];              // NRx2
    logic [3:0]  vol    [2];
    logic [2:0]  env_t  [2];
    logic [10:0] freq   [2];
    logic [13:0] tmr    [2];
    logic [2:0]  dpos   [2];
    logic        on     [2];

    // channel 3 (wave)
    logic        w_dac, w_on, w_len_en;
    logic [8:0]  w_len;
    logic [1:0]  w_vol;
    logic [10:0] w_freq;
    logic [12:0] w_tmr;
    logic [4:0]  w_pos;
    logic [3:0]  w_smp;
    logic [7:0]  wave [16];

    // channel 4 (noise)
    logic        n_on, n_len_en;
    logic [6:0]  n_len;
    logic [7:0]  n_env, n_poly;
    logic [3:0]  n_vol;
    logic [2:0]  n_env_t;
    logic [21:0] n_tmr;
    logic [14:0] lfsr;

    function automatic logic duty_bit(input logic [1:0] d, input logic [2:0] p);
        logic [7:0] t;
        case (d)
            2'd0: t = 8'b0000_0001;
            2'd1: t = 8'b1000_0001;
            2'd2: t = 8'b1000_0111;
            default: t = 8'b0111_1110;
        endcase
        return t[p];
    endfunction

    function automatic logic [11:0] sweep_calc(input logic [10:0] sh, input logic neg,
                                               input logic [2:0] s);
        logic [11:0] d;
        d = {1'b0, sh >> s};
        return neg ? {1'b0, sh} - d : {1'b0, sh} + d;
    endfunction

    wire [21:0] n_period = ((n_poly[2:0] == 3'd0) ? 22'd8 : {15'd0, n_poly[2:0], 4'd0}) << n_poly[7:4];

    wire wr = mce && we && (power || wa == 6'h16 || wa[5:4] == 2'b10 ||
                            wa == 6'h01 || wa == 6'h06 || wa == 6'h0B || wa == 6'h10);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // state left by the boot ROM (DMG)
            power <= 1'b1; fs <= 3'd0; nr50 <= 8'h77; nr51 <= 8'hF3;
            sw_per <= 3'd0; sw_sh <= 3'd0; sw_tmr <= 3'd0; sw_neg <= 1'b0; sw_en <= 1'b0;
            sw_shadow <= 11'd0;
            for (int c = 0; c < 2; c++) begin
                duty[c] <= 2'd0; len[c] <= 7'd0; len_en[c] <= 1'b0; env[c] <= 8'h00;
                vol[c] <= 4'd0; env_t[c] <= 3'd0; freq[c] <= 11'd0; tmr[c] <= 14'd0;
                dpos[c] <= 3'd0; on[c] <= 1'b0;
            end
            duty[0] <= 2'd2; env[0] <= 8'hF3; on[0] <= 1'b1;
            w_dac <= 1'b0; w_on <= 1'b0; w_len_en <= 1'b0; w_len <= 9'd0; w_vol <= 2'd0;
            w_freq <= 11'd0; w_tmr <= 13'd0; w_pos <= 5'd0; w_smp <= 4'd0;
            for (int i = 0; i < 16; i++) wave[i] <= 8'h00;
            n_on <= 1'b0; n_len_en <= 1'b0; n_len <= 7'd0; n_env <= 8'h00; n_poly <= 8'h00;
            n_vol <= 4'd0; n_env_t <= 3'd0; n_tmr <= 22'd0; lfsr <= 15'h7FFF;
        end else begin
            // ---------------- frame sequencer ----------------
            if (ce && apu_step && power) begin
                fs <= fs + 3'd1;
                if (!fs[0]) begin                                   // length: steps 0 2 4 6
                    for (int c = 0; c < 2; c++)
                        if (len_en[c] && len[c] != 7'd0) begin
                            len[c] <= len[c] - 7'd1;
                            if (len[c] == 7'd1) on[c] <= 1'b0;
                        end
                    if (w_len_en && w_len != 9'd0) begin
                        w_len <= w_len - 9'd1;
                        if (w_len == 9'd1) w_on <= 1'b0;
                    end
                    if (n_len_en && n_len != 7'd0) begin
                        n_len <= n_len - 7'd1;
                        if (n_len == 7'd1) n_on <= 1'b0;
                    end
                end
                if (fs == 3'd2 || fs == 3'd6) begin                 // sweep
                    if (sw_tmr != 3'd0) sw_tmr <= sw_tmr - 3'd1;
                    if (sw_tmr == 3'd1 || sw_tmr == 3'd0) begin
                        logic [11:0] nf;
                        sw_tmr <= (sw_per == 3'd0) ? 3'd7 : sw_per - 3'd1;
                        if (sw_en && sw_per != 3'd0) begin
                            nf = sweep_calc(sw_shadow, sw_neg, sw_sh);
                            if (nf[11]) on[0] <= 1'b0;
                            else if (sw_sh != 3'd0) begin
                                logic [11:0] n2;
                                sw_shadow <= nf[10:0];
                                freq[0]   <= nf[10:0];
                                n2 = sweep_calc(nf[10:0], sw_neg, sw_sh);
                                if (n2[11]) on[0] <= 1'b0;
                            end
                        end
                    end
                end
                if (fs == 3'd7) begin                               // envelope
                    for (int c = 0; c < 2; c++)
                        if (env[c][2:0] != 3'd0) begin
                            if (env_t[c] <= 3'd1) begin
                                env_t[c] <= env[c][2:0];
                                if (env[c][3] && vol[c] != 4'hF) vol[c] <= vol[c] + 4'd1;
                                if (!env[c][3] && vol[c] != 4'h0) vol[c] <= vol[c] - 4'd1;
                            end else env_t[c] <= env_t[c] - 3'd1;
                        end
                    if (n_env[2:0] != 3'd0) begin
                        if (n_env_t <= 3'd1) begin
                            n_env_t <= n_env[2:0];
                            if (n_env[3] && n_vol != 4'hF) n_vol <= n_vol + 4'd1;
                            if (!n_env[3] && n_vol != 4'h0) n_vol <= n_vol - 4'd1;
                        end else n_env_t <= n_env_t - 3'd1;
                    end
                end
            end

            // ---------------- channel timers (T-cycles) ----------------
            if (ce && power) begin
                for (int c = 0; c < 2; c++) begin
                    if (tmr[c] <= 14'd1) begin
                        tmr[c]  <= {(12'd2048 - {1'b0, freq[c]}), 2'b00};
                        dpos[c] <= dpos[c] + 3'd1;
                    end else tmr[c] <= tmr[c] - 14'd1;
                end
                if (w_tmr <= 13'd1) begin
                    logic [4:0] np;
                    logic [7:0] wb;
                    np = w_pos + 5'd1;
                    wb = wave[np[4:1]];
                    w_tmr <= {(12'd2048 - {1'b0, w_freq}), 1'b0};
                    if (w_on) begin
                        w_pos <= np;
                        w_smp <= np[0] ? wb[3:0] : wb[7:4];
                    end
                end else w_tmr <= w_tmr - 13'd1;
                if (n_tmr <= 22'd1) begin
                    logic x;
                    n_tmr <= n_period;
                    x = lfsr[0] ^ lfsr[1];
                    lfsr <= {x, lfsr[14:8], n_poly[3] ? x : lfsr[7], lfsr[6:1]};
                end else n_tmr <= n_tmr - 22'd1;
            end

            // ---------------- register writes ----------------
            if (wr) begin
                case (wa)
                    6'h00: begin sw_per <= wd[6:4]; sw_neg <= wd[3]; sw_sh <= wd[2:0]; end
                    6'h01, 6'h06: begin
                        if (power) duty[wa == 6'h06] <= wd[7:6];
                        len[wa == 6'h06] <= 7'd64 - {1'b0, wd[5:0]};
                    end
                    6'h02, 6'h07: begin
                        env[wa == 6'h07] <= wd;
                        if (wd[7:3] == 5'd0) on[wa == 6'h07] <= 1'b0;
                    end
                    6'h03, 6'h08: freq[wa == 6'h08][7:0] <= wd;
                    6'h04, 6'h09: begin
                        logic c;
                        c = (wa == 6'h09);
                        freq[c][10:8] <= wd[2:0];
                        len_en[c] <= wd[6];
                        if (wd[7]) begin                              // trigger
                            on[c]    <= (env[c][7:3] != 5'd0);
                            if (len[c] == 7'd0) len[c] <= 7'd64;
                            tmr[c]   <= {(12'd2048 - {1'b0, wd[2:0], freq[c][7:0]}), 2'b00};
                            vol[c]   <= env[c][7:4];
                            env_t[c] <= env[c][2:0];
                            if (!c) begin
                                logic [11:0] nf;
                                sw_shadow <= {wd[2:0], freq[0][7:0]};
                                sw_tmr    <= (sw_per == 3'd0) ? 3'd7 : sw_per - 3'd1;
                                sw_en     <= (sw_per != 3'd0) || (sw_sh != 3'd0);
                                nf = sweep_calc({wd[2:0], freq[0][7:0]}, sw_neg, sw_sh);
                                if (sw_sh != 3'd0 && nf[11]) on[0] <= 1'b0;
                            end
                        end
                    end
                    6'h0A: begin w_dac <= wd[7]; if (!wd[7]) w_on <= 1'b0; end
                    6'h0B: w_len <= 9'd256 - {1'b0, wd};
                    6'h0C: w_vol <= wd[6:5];
                    6'h0D: w_freq[7:0] <= wd;
                    6'h0E: begin
                        w_freq[10:8] <= wd[2:0];
                        w_len_en <= wd[6];
                        if (wd[7]) begin
                            w_on  <= w_dac;
                            if (w_len == 9'd0) w_len <= 9'd256;
                            w_tmr <= {(12'd2048 - {1'b0, wd[2:0], w_freq[7:0]}), 1'b0} + 13'd6;
                            w_pos <= 5'd0;
                        end
                    end
                    6'h10: n_len <= 7'd64 - {1'b0, wd[5:0]};
                    6'h11: begin n_env <= wd; if (wd[7:3] == 5'd0) n_on <= 1'b0; end
                    6'h12: n_poly <= wd;
                    6'h13: begin
                        n_len_en <= wd[6];
                        if (wd[7]) begin
                            n_on <= (n_env[7:3] != 5'd0);
                            if (n_len == 7'd0) n_len <= 7'd64;
                            n_tmr   <= n_period;
                            n_vol   <= n_env[7:4];
                            n_env_t <= n_env[2:0];
                            lfsr    <= 15'h7FFF;
                        end
                    end
                    6'h14: nr50 <= wd;
                    6'h15: nr51 <= wd;
                    6'h16: begin
                        if (!wd[7] && power) begin
                            // power off: clear every register (wave RAM kept)
                            nr50 <= 8'h00; nr51 <= 8'h00; fs <= 3'd0;
                            sw_per <= 3'd0; sw_neg <= 1'b0; sw_sh <= 3'd0; sw_en <= 1'b0;
                            for (int c = 0; c < 2; c++) begin
                                duty[c] <= 2'd0; len_en[c] <= 1'b0; env[c] <= 8'h00;
                                freq[c] <= 11'd0; on[c] <= 1'b0; vol[c] <= 4'd0;
                            end
                            w_dac <= 1'b0; w_on <= 1'b0; w_len_en <= 1'b0; w_vol <= 2'd0;
                            w_freq <= 11'd0;
                            n_on <= 1'b0; n_len_en <= 1'b0; n_env <= 8'h00; n_poly <= 8'h00;
                            n_vol <= 4'd0;
                        end
                        if (wd[7] && !power) begin
                            fs <= 3'd0;
                            for (int c = 0; c < 2; c++) dpos[c] <= 3'd0;
                        end
                        power <= wd[7];
                    end
                    default: if (wa[5:4] == 2'b10) wave[wa[3:0]] <= wd;
                endcase
            end
        end
    end

    // ---------------- reads ----------------
    always_comb begin
        case (ra)
            6'h00: rq = {1'b1, sw_per, sw_neg, sw_sh};
            6'h01: rq = {duty[0], 6'h3F};
            6'h02: rq = env[0];
            6'h04: rq = {1'b1, len_en[0], 6'h3F};
            6'h06: rq = {duty[1], 6'h3F};
            6'h07: rq = env[1];
            6'h09: rq = {1'b1, len_en[1], 6'h3F};
            6'h0A: rq = {w_dac, 7'h7F};
            6'h0C: rq = {1'b1, w_vol, 5'h1F};
            6'h0E: rq = {1'b1, w_len_en, 6'h3F};
            6'h11: rq = n_env;
            6'h12: rq = n_poly;
            6'h13: rq = {1'b1, n_len_en, 6'h3F};
            6'h14: rq = nr50;
            6'h15: rq = nr51;
            6'h16: rq = {power, 3'b111, n_on, w_on, on[1], on[0]};
            default: rq = (ra[5:4] == 2'b10) ? wave[ra[3:0]] : 8'hFF;
        endcase
    end

    // ---------------- DACs and mixer ----------------
    logic [3:0] d [4];
    logic       dac [4];
    always_comb begin
        dac[0] = env[0][7:3] != 5'd0;
        dac[1] = env[1][7:3] != 5'd0;
        dac[2] = w_dac;
        dac[3] = n_env[7:3] != 5'd0;
        d[0] = (on[0] && duty_bit(duty[0], dpos[0])) ? vol[0] : 4'd0;
        d[1] = (on[1] && duty_bit(duty[1], dpos[1])) ? vol[1] : 4'd0;
        d[2] = (w_on && w_vol != 2'd0) ? (w_smp >> (w_vol - 2'd1)) : 4'd0;
        d[3] = (n_on && !lfsr[0]) ? n_vol : 4'd0;
    end

    always_comb begin
        logic signed [7:0] sl, sr;
        logic signed [5:0] s;
        sl = 8'sd0; sr = 8'sd0;
        for (int c = 0; c < 4; c++) begin
            s = dac[c] ? $signed({1'b0, d[c], 1'b0}) - 6'sd15 : 6'sd0;
            if (nr51[c])     sl = sl + 8'(s);
            if (nr51[c + 4]) sr = sr + 8'(s);
        end
        l    = power ? 10'(sl * $signed({1'b0, nr50[6:4]} + 4'sd1)) : 10'sd0;
        r    = power ? 10'(sr * $signed({1'b0, nr50[2:0]} + 4'sd1)) : 10'sd0;
        mono = 11'(l) + 11'(r);
    end
    assign ch_on = {n_on, w_on, on[1], on[0]};
endmodule
