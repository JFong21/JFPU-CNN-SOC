// RDS block sync, error correction and groups (fm_model.Rds.bit, check, block), one data bit at a time.
//
// The last 26 bits are a block when their syndrome (the remainder by g(x) = x^10 + x^8 + x^7 + x^5 +
// x^4 + x^3 + 1) is one of the offset words A B C C' D. Searching: two such blocks 26 bits apart, in
// order (A B, B C, B C', C D, C' D, D A), give sync. In sync, every 26th bit is a block of the
// expected kind: syndrome ^ offset = 0: good; else fm_corr (burst of up to maxb bits) corrects it, or
// it is bad. C or C' follows from the group's B when B was good. RDS_LOSS bad blocks in a row lose sync.
// A block of kind A starts a group (the rest marked bad until they come); D ends it: the group goes out.
module fm_rdsblk (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [2:0]  maxb,
    input  logic        bv,
    input  logic        bd,
    output logic        kv,              // a block: kind 0 A 1 B 2 C 3 C' 4 D, status 0 good 1 corrected 2 bad
    output logic [2:0]  kt,
    output logic [1:0]  ks,
    output logic        gv,              // a group
    output logic [63:0] gd,              // A B C D
    output logic [7:0]  gs,              // statuses, A in [7:6]
    output logic        gcp,             // C was C'
    output logic        sync,
    output logic [15:0] n_sync,
    output logic [15:0] n_loss
);
`include "fm_tables.svh"
    localparam logic [9:0] OA = 10'h0FC, OB = 10'h198, OC = 10'h168, OCP = 10'h350, OD = 10'h1B4;
    function automatic logic [9:0] synd(input logic [25:0] r);
        logic [25:0] x;
        x = r;
        for (int k = 25; k >= 10; k--) if (x[k]) x = x ^ (26'h5B9 << (k - 10));
        return x[9:0];
    endfunction
    function automatic logic [9:0] offw(input logic [2:0] t);
        case (t)
            3'd0: return OA; 3'd1: return OB; 3'd2: return OC; 3'd3: return OCP; default: return OD;
        endcase
    endfunction
    function automatic logic [2:0] nextk(input logic [2:0] t);
        case (t)
            3'd0: return 3'd1; 3'd1: return 3'd2; 3'd2, 3'd3: return 3'd4; default: return 3'd0;
        endcase
    endfunction

    logic [25:0] r;
    logic        have_prev;
    logic [2:0]  prev_t;
    logic [4:0]  age;                    // bits since the last candidate, up to 27
    logic [4:0]  cnt;
    logic [2:0]  expk;
    logic [4:0]  bad_run;
    logic [15:0] grp [4];
    logic [1:0]  gst [4];
    logic        gcpr;
    // the check pipeline: 1 syndrome, 2 correction lookup, 3 block
    logic [1:0]  ph;
    logic [2:0]  ck;
    logic [9:0]  es;
    logic [29:0] ce;
    logic [25:0] rr;
    logic        blk_v;
    logic [2:0]  blk_t;
    logic [15:0] blk_d;
    logic [1:0]  blk_s;
    wire  [9:0]  sy = synd(r);

    always_ff @(posedge clk) ce <= fm_corr(es);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r <= '0; have_prev <= 1'b0; prev_t <= '0; age <= '0; cnt <= '0; expk <= '0; bad_run <= '0;
            for (int k = 0; k < 4; k++) begin grp[k] <= '0; gst[k] <= 2'd2; end
            gcpr <= 1'b0; ph <= '0; ck <= '0; es <= '0; rr <= '0; blk_v <= 1'b0; blk_t <= '0; blk_d <= '0; blk_s <= '0;
            sync <= 1'b0; n_sync <= '0; n_loss <= '0; kv <= 1'b0; kt <= '0; ks <= '0; gv <= 1'b0; gd <= '0; gs <= '0; gcp <= 1'b0;
        end else begin
            blk_v <= 1'b0;
            kv <= 1'b0;
            gv <= 1'b0;
            if (bv) begin
                r <= {r[24:0], bd};
                if (age != 5'd27) age <= age + 1'b1;
                if (sync) cnt <= cnt + 1'b1;
                ph <= 2'd1;
            end
            // a clock after the bit: r holds it
            if (ph == 2'd1) begin
                ph <= 2'd0;
                if (!sync) begin
                    automatic logic       hit = 1'b1;
                    automatic logic [2:0] t = 3'd0;
                    case (sy)
                        OA: t = 3'd0; OB: t = 3'd1; OC: t = 3'd2; OCP: t = 3'd3; OD: t = 3'd4;
                        default: hit = 1'b0;
                    endcase
                    if (hit) begin
                        if (have_prev && age == 5'd26 && (nextk(prev_t) == t || (prev_t == 3'd1 && t == 3'd3))) begin
                            sync <= 1'b1; n_sync <= n_sync + 1'b1; bad_run <= '0; cnt <= '0;
                            blk_v <= 1'b1; blk_t <= t; blk_d <= r[25:10]; blk_s <= 2'd0;
                            expk <= nextk(t);
                        end else begin
                            have_prev <= 1'b1; prev_t <= t; age <= '0;
                        end
                    end
                end else if (cnt == 5'd26) begin
                    automatic logic [2:0] t = expk;
                    cnt <= '0;
                    if (t == 3'd2) begin
                        if (gst[1] != 2'd2) t = grp[1][11] ? 3'd3 : 3'd2;
                        else if (sy == OCP) t = 3'd3;
                    end
                    ck <= t; es <= sy ^ offw(t); rr <= r;
                    ph <= 2'd2;
                end
            end
            if (ph == 2'd2) ph <= 2'd3;                   // fm_corr(es) is read
            if (ph == 2'd3) begin
                automatic logic [1:0]  s;
                automatic logic [15:0] d;
                ph <= 2'd0;
                if (es == '0) begin s = 2'd0; d = rr[25:10]; end
                else if (ce[29] && ce[28:26] <= maxb) begin s = 2'd1; d = 16'((rr ^ ce[25:0]) >> 10); end
                else begin s = 2'd2; d = rr[25:10]; end
                blk_v <= 1'b1; blk_t <= ck; blk_d <= d; blk_s <= s;
                expk <= nextk(ck);
                if (s == 2'd2) begin
                    if (bad_run + 1'b1 >= 5'(FM_RDS_LOSS)) begin
                        sync <= 1'b0; have_prev <= 1'b0; n_loss <= n_loss + 1'b1; bad_run <= '0;
                    end else bad_run <= bad_run + 1'b1;
                end else bad_run <= '0;
            end
            // the block into its group
            if (blk_v) begin
                automatic logic [1:0] slot = (blk_t == 3'd0) ? 2'd0 : (blk_t == 3'd1) ? 2'd1 : (blk_t == 3'd4) ? 2'd3 : 2'd2;
                kv <= 1'b1; kt <= blk_t; ks <= blk_s;
                if (slot == 2'd0) begin
                    grp[1] <= '0; grp[2] <= '0; grp[3] <= '0; gst[1] <= 2'd2; gst[2] <= 2'd2; gst[3] <= 2'd2; gcpr <= 1'b0;
                end
                grp[slot] <= blk_d; gst[slot] <= blk_s;
                if (slot == 2'd2) gcpr <= blk_t == 3'd3;
                if (slot == 2'd3) begin
                    gv <= 1'b1; gd <= {grp[0], grp[1], grp[2], blk_d}; gs <= {gst[0], gst[1], gst[2], blk_s};
                    gcp <= gcpr;
                end
            end
        end
    end
endmodule
