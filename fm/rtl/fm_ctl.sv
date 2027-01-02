// The receiver's settings, from the keyboard (PS/2 scan set 2 bytes from synth's sy_ps2) and from the
// PC ('C' datagrams, fm_udp). fm_model.CFG_DEF after reset.
//
//   Left / Right   tune -/+ 100 kHz (-1000..+1000)       M  mode: auto blend, mono, stereo
//   Up / Down      seek: the next 100 kHz channel up/down whose band level (fm_spec) reaches
//                  FM_SC_SEEK_L, wrapping; unchanged if none of the 20 others does
//   D  de-emphasis: 50 us, 75 us, off                    + / -  volume 0..16 (either +/- key)
//   R  clear RDS (also after every retune)
// A 'C' datagram's 12 bytes (fm_model.cfg_bytes): tune kHz (16, signed), mode, de-emphasis, volume,
// RDS burst fix length, flags (bit 0: clear RDS), band centre kHz (24), 0, 0. Big-endian.
// Key codes held down repeat (the keyboard's typematic), which steps the tuning; a break code (F0 xx)
// is skipped, and a bad frame forgets a pending E0/F0.
module fm_ctl (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               kb_v,
    input  logic [7:0]         kb_d,
    input  logic               kb_err,
    input  logic               cfg_v,
    input  logic [7:0]         cfg_b [12],
    // seek: fm_spec's level RAM
    output logic               sk_req,
    output logic [8:0]         sk_bin,
    input  logic               sk_ack,
    input  logic [12:0]        sk_d,
    // settings
    output logic signed [11:0] tune,
    output logic [15:0]        tune_inc,
    output logic [1:0]         mode,
    output logic [1:0]         deemph,
    output logic [4:0]         vol,
    output logic [2:0]         maxb,
    output logic [19:0]        centre,
    output logic               rds_clr,
    output logic               seeking,
    output logic [15:0]        n_keys
);
    `include "fm_tables.svh"
    assign tune_inc = 16'(32'(tune) * 32);

    logic        e0, f0;
    logic        sk_on, sk_dn;
    logic [4:0]  sk_n;
    logic signed [11:0] cand;
    assign seeking = sk_on;
    wire signed [11:0] nxt0 = cand + (sk_dn ? -12'sd100 : 12'sd100);
    wire signed [12:0] nxw  = (nxt0 > 12'sd1000) ? 13'(nxt0) - 13'sd2100 : (nxt0 < -12'sd1000) ? 13'(nxt0) + 13'sd2100 : 13'(nxt0);
    wire signed [11:0] nxt  = 12'(nxw);        // wrapped back into -1000..+1000

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            e0 <= 1'b0; f0 <= 1'b0; tune <= '0; mode <= 2'd0; deemph <= 2'd1; vol <= 5'd8; maxb <= 3'd2;
            centre <= 20'd98000; rds_clr <= 1'b0; sk_on <= 1'b0; sk_dn <= 1'b0; sk_n <= '0; cand <= '0;
            sk_req <= 1'b0; sk_bin <= '0; n_keys <= '0;
        end else begin
            rds_clr <= 1'b0;
            if (cfg_v) begin
                automatic logic signed [15:0] t = $signed({cfg_b[0], cfg_b[1]});
                tune   <= (t > 16'sd1000) ? 12'sd1000 : (t < -16'sd1000) ? -12'sd1000 : 12'(t);
                mode   <= (cfg_b[2] > 8'd2) ? 2'd0 : cfg_b[2][1:0];
                deemph <= (cfg_b[3] > 8'd2) ? 2'd1 : cfg_b[3][1:0];
                vol    <= (cfg_b[4] > 8'd16) ? 5'd16 : cfg_b[4][4:0];
                maxb   <= (cfg_b[5] > 8'd5) ? 3'd5 : cfg_b[5][2:0];
                centre <= 20'({cfg_b[7], cfg_b[8], cfg_b[9]});
                rds_clr <= cfg_b[6][0] || $signed({cfg_b[0], cfg_b[1]}) != 16'(tune);
                sk_on <= 1'b0; sk_req <= 1'b0;
            end else if (sk_on) begin
                // one candidate a read: ask, wait, take it or go on
                if (!sk_req) begin
                    cand <= nxt; sk_bin <= 9'(nxt >>> 2); sk_req <= 1'b1;
                end else if (sk_ack) begin
                    sk_req <= 1'b0;
                    sk_n <= sk_n + 1'b1;
                    if (sk_d[12:3] >= 10'(FM_SC_SEEK_L)) begin
                        sk_on <= 1'b0; tune <= cand; rds_clr <= cand != tune;
                    end else if (sk_n == 5'd19) sk_on <= 1'b0;
                end
            end else if (kb_err) begin
                e0 <= 1'b0; f0 <= 1'b0;
            end else if (kb_v) begin
                if (kb_d == 8'hE0) e0 <= 1'b1;
                else if (kb_d == 8'hF0) f0 <= 1'b1;
                else begin
                    e0 <= 1'b0; f0 <= 1'b0;
                    if (!f0) begin
                        n_keys <= n_keys + 1'b1;
                        if (e0) case (kb_d)
                            8'h6B: if (tune > -12'sd1000) begin tune <= tune - 12'sd100; rds_clr <= 1'b1; end
                            8'h74: if (tune < 12'sd1000)  begin tune <= tune + 12'sd100; rds_clr <= 1'b1; end
                            8'h75: begin sk_on <= 1'b1; sk_dn <= 1'b0; sk_n <= '0; cand <= tune; end
                            8'h72: begin sk_on <= 1'b1; sk_dn <= 1'b1; sk_n <= '0; cand <= tune; end
                            default: ;
                        endcase
                        else case (kb_d)
                            8'h3A: mode <= (mode == 2'd2) ? 2'd0 : mode + 1'b1;                        // M
                            8'h23: deemph <= (deemph == 2'd2) ? 2'd0 : deemph + 1'b1;                  // D: 50, 75, off
                            8'h2D: rds_clr <= 1'b1;                                                    // R
                            8'h55, 8'h79: if (vol != 5'd16) vol <= vol + 1'b1;                         // = + / keypad +
                            8'h4E, 8'h7B: if (vol != 5'd0) vol <= vol - 1'b1;                          // - / keypad -
                            default: ;
                        endcase
                    end
                end
            end
        end
    end
endmodule
