// RDS group decoder (fm_model.RdsDecoder): PI, PTY, TP, TA, the programme service name (group 0),
// radiotext (group 2, version A: 4 characters a group, B: 2) and clock time (group 4A).
// A block counts when its status is good or corrected. A PS pair or a radiotext pair is shown only
// once the same value came twice in a row for its place; so are PI and PTY/TP. What acts on one
// reception needs clean (uncorrected) blocks: TA and a changed radiotext A/B flag (which clears the
// text) a clean B, clock time a clean B, C and D. A burst correction of a noisy block is wrong often
// enough (guide 93) that one must never be shown by itself.
// The screen reads the characters through ps_a/rt_a (combinational).
module fm_rdsdec (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        clr,             // forget everything (retune)
    input  logic        gv,
    input  logic [63:0] gd,
    input  logic [7:0]  gs,
    input  logic        gcp,
    output logic        pi_v,
    output logic [15:0] pi,
    output logic [4:0]  pty,
    output logic        tp,
    output logic        ta,
    output logic        ct_v,
    output logic [16:0] ct_mjd,
    output logic [4:0]  ct_h,
    output logic [5:0]  ct_m,
    output logic signed [5:0] ct_off,    // half hours
    input  logic [2:0]  ps_a,
    output logic [7:0]  ps_c,
    input  logic [5:0]  rt_a,
    output logic [7:0]  rt_c
);
    logic [7:0]  ps [8];
    logic [16:0] psc [4];                // {valid, value}
    logic [7:0]  rt [64];
    logic [16:0] rtc [32];
    logic        ab_v, ab;
    logic [16:0] pic;                    // {valid, value}: the last PI received
    logic [6:0]  btc;                    // {valid, TP, PTY}: the last received
    assign ps_c = ps[ps_a];
    assign rt_c = rt[rt_a];

    wire [15:0] a = gd[63:48], b = gd[47:32], c = gd[31:16], d = gd[15:0];
    wire ok0 = gs[7:6] != 2'd2, ok1 = gs[5:4] != 2'd2, ok2 = gs[3:2] != 2'd2, ok3 = gs[1:0] != 2'd2;
    wire cl1 = gs[5:4] == 2'd0, cl2 = gs[3:2] == 2'd0, cl3 = gs[1:0] == 2'd0;
    wire        pin_v = ok0 || (gcp && ok2);
    wire [15:0] pin   = ok0 ? a : c;

    // the same clear for the reset and for clr (synchronous: clr is a retune, not a reset)
`define FM_RDSDEC_CLEAR \
            pi_v <= 1'b0; pi <= '0; pty <= '0; tp <= 1'b0; ta <= 1'b0; ct_v <= 1'b0; ct_mjd <= '0; ct_h <= '0; ct_m <= '0; \
            ct_off <= '0; ab_v <= 1'b0; ab <= 1'b0; pic <= '0; btc <= '0; \
            for (int k = 0; k < 8; k++) ps[k] <= 8'h20; \
            for (int k = 0; k < 4; k++) psc[k] <= '0; \
            for (int k = 0; k < 64; k++) rt[k] <= 8'h20; \
            for (int k = 0; k < 32; k++) rtc[k] <= '0;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            `FM_RDSDEC_CLEAR
        end else if (clr) begin
            `FM_RDSDEC_CLEAR
        end else if (gv) begin
            if (pin_v) begin
                if (pic == {1'b1, pin}) begin pi_v <= 1'b1; pi <= pin; end
                pic <= {1'b1, pin};
            end
            if (ok1) begin
                if (btc == {1'b1, b[10:5]}) begin tp <= b[10]; pty <= b[9:5]; end
                btc <= {1'b1, b[10:5]};
                if (b[15:12] == 4'd0 && ok3) begin
                    if (cl1) ta <= b[4];
                    if (psc[b[1:0]] == {1'b1, d}) begin
                        ps[{b[1:0], 1'b0}] <= d[15:8];
                        ps[{b[1:0], 1'b1}] <= d[7:0];
                    end
                    psc[b[1:0]] <= {1'b1, d};
                end
                if (b[15:12] == 4'd2 && !(ab_v && b[4] != ab && !cl1)) begin   // a change of text needs a clean B
                    automatic logic flip = ab_v && b[4] != ab;
                    ab_v <= 1'b1; ab <= b[4];
                    for (int h = 0; h < 32; h++) begin
                        automatic logic [16:0] cand = flip ? 17'd0 : rtc[h];
                        automatic logic [7:0]  c0 = flip ? 8'h20 : rt[2 * h], c1 = flip ? 8'h20 : rt[2 * h + 1];
                        automatic logic        hit = 1'b0;
                        automatic logic [15:0] v = '0;
                        if (!b[11]) begin
                            if (5'(h) == {b[3:0], 1'b0} && ok2) begin hit = 1'b1; v = c; end
                            if (5'(h) == {b[3:0], 1'b1} && ok3) begin hit = 1'b1; v = d; end
                        end else if (5'(h) == {1'b0, b[3:0]} && ok3) begin hit = 1'b1; v = d; end
                        if (hit) begin
                            if (cand == {1'b1, v}) begin c0 = v[15:8]; c1 = v[7:0]; end
                            cand = {1'b1, v};
                        end
                        rtc[h] <= cand; rt[2 * h] <= c0; rt[2 * h + 1] <= c1;
                    end
                end
                if (b[15:11] == 5'b01000 && cl1 && cl2 && cl3) begin
                    ct_v <= 1'b1;
                    ct_mjd <= {b[1:0], c[15:1]};
                    ct_h <= {c[0], d[15:12]};
                    ct_m <= d[11:6];
                    ct_off <= d[5] ? -$signed({1'b0, d[4:0]}) : $signed({1'b0, d[4:0]});
                end
            end
        end
    end
`undef FM_RDSDEC_CLEAR
endmodule
