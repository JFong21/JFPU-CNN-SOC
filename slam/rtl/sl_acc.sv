// The score grid of one heading and the search for the best candidate (sl_model.Slam.match).
//
// The raw grid (19 x 19 sums, dy rows of 19 dx lanes) is a ring of rows: each add (one beam, one map
// row: 19 cell scores) goes into row 0 and the ring turns, so row 0 is always the next dy. A beam
// brings 19 rows in dy order, so after every beam the ring is back where it started; no row is
// ever selected by a multiplexer.
// Readout (go): the ring turns 19 times more, rows cleared behind it. At turns 0..16, rows 0..2
// are raw dy = j-9..j-7: stage A blurs them ([1 2 1] down, then across: blurred row dy = j - 8, 17
// lanes dx = -8..8) and takes the penalty off (pxy (|dx| + |dy|) + pth, both worked out at go from
// the beams used: pxy = (lxy (used + 16)) >> 4, pth = (lth |k| (used + 16)) >> 4); stage B finds the row's best lane (ties: the lower
// dx); stage C keeps the best so far (strictly better only, so ties go to the earlier heading,
// then row). first clears the best at a scan's first heading.
module sl_acc import sl_pkg::*; (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               add_v,
    input  logic [6:0]         add_sc [NR],
    input  logic               go,             // readout of heading k
    input  logic               first,          // (with go) the scan's first heading
    input  logic signed [4:0]  k,
    input  logic [9:0]         used,
    input  logic [7:0]         lxy, lth,
    output logic               busy,
    output logic               done,            // a pulse: best_* are final for this heading
    output logic signed [PSW-1:0] best_ps,
    output logic [20:0]        best_score,
    output logic signed [4:0]  best_dx, best_dy, best_k,
    output logic [9:0]         best_used
);
    logic [RAWW-1:0] ring [NR][NR];
    logic [4:0]      turn;
    logic            rd;                       // readout under way
    logic signed [4:0] k_q;
    logic [9:0]      used_q;
    logic [13:0]     pxy;                      // the heading's penalty a cell of shift
    logic [17:0]     pth;                      // its heading penalty

    // ---- the ring -------------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int r = 0; r < NR; r++) for (int l = 0; l < NR; l++) ring[r][l] <= '0;
        end else if (add_v || rd) begin
            for (int r = 0; r < NR - 1; r++) ring[r] <= ring[r + 1];
            for (int l = 0; l < NR; l++) ring[NR - 1][l] <= rd ? '0 : ring[0][l] + RAWW'(add_sc[l]);
        end
    end

    // ---- readout control -------------------------------------------------------------------------
    logic a_v, b_v, c_v, last_a, last_b, last_c;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd <= 1'b0; turn <= '0; k_q <= '0; used_q <= '0; pxy <= '0; pth <= '0;
        end else if (!rd) begin
            if (go) begin
                automatic logic [3:0]  ak = k[4] ? 4'(-k) : 4'(k);
                /* verilator lint_off UNUSEDSIGNAL */
                automatic logic [9:0]  u16 = used + 10'd16;
                automatic logic [17:0] pu = 18'(lxy) * 18'(u16);
                automatic logic [21:0] tu = 22'(12'(lth) * 12'(ak)) * 22'(u16);   // low 4 bits: the / 16
                /* verilator lint_on UNUSEDSIGNAL */
                rd <= 1'b1; turn <= '0; k_q <= k; used_q <= used;
                pxy <= pu[17:4]; pth <= tu[21:4];
            end
        end else begin
            turn <= turn + 1'b1;
            if (turn == 5'(NR - 1)) rd <= 1'b0;
        end
    end
    assign busy = rd || a_v || b_v || c_v;

    // ---- stage A: blur, penalty -------------------------------------------------------------------
    logic signed [PSW-1:0] ps_a [NW];
    logic [20:0]           bl_a [NW];
    logic signed [4:0]     dy_a;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            a_v <= 1'b0; last_a <= 1'b0; dy_a <= '0;
            for (int l = 0; l < NW; l++) begin ps_a[l] <= '0; bl_a[l] <= '0; end
        end else begin
            a_v <= rd && turn < 5'(NW);
            last_a <= rd && turn == 5'(NW - 1);
            if (rd && turn < 5'(NW)) begin
                automatic logic [18:0] vs [NR];
                automatic logic [4:0]  ady = (turn >= 5'd8) ? turn - 5'd8 : 5'd8 - turn;
                automatic logic [18:0] pdy = 19'(pxy) * 19'(ady) + 19'(pth);
                for (int l = 0; l < NR; l++) vs[l] = 19'(ring[0][l]) + 19'({ring[1][l], 1'b0}) + 19'(ring[2][l]);
                for (int l = 0; l < NW; l++) begin
                    automatic logic [20:0] b = 21'(vs[l]) + 21'({vs[l + 1], 1'b0}) + 21'(vs[l + 2]);
                    automatic logic [17:0] pdx = 18'(pxy) * 18'((l >= 8) ? l - 8 : 8 - l);
                    bl_a[l] <= b;
                    ps_a[l] <= $signed(PSW'(b)) - $signed(PSW'(pdx)) - $signed(PSW'(pdy));
                end
                dy_a <= 5'(turn) - 5'sd8;
            end
        end
    end

    // ---- stage B: the row's best lane ---------------------------------------------------------------
    logic signed [PSW-1:0] ps_b;
    logic [20:0]           bl_b;
    logic signed [4:0]     dx_b, dy_b;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b_v <= 1'b0; last_b <= 1'b0; ps_b <= '0; bl_b <= '0; dx_b <= '0; dy_b <= '0;
        end else begin
            b_v <= a_v; last_b <= last_a;
            if (a_v) begin
                automatic logic signed [PSW-1:0] tp [32];
                automatic logic [20:0]           tb [32];
                automatic logic [4:0]            ti [32];
                for (int i = 0; i < 32; i++) begin
                    tp[i] = (i < NW) ? ps_a[i] : {1'b1, {(PSW - 1){1'b0}}};
                    tb[i] = (i < NW) ? bl_a[i] : '0;
                    ti[i] = 5'(i);
                end
                for (int w = 16; w >= 1; w = w / 2)
                    for (int i = 0; i < w; i++)
                        if (!(tp[2 * i] >= tp[2 * i + 1])) begin
                            tp[i] = tp[2 * i + 1]; tb[i] = tb[2 * i + 1]; ti[i] = ti[2 * i + 1];
                        end else begin
                            tp[i] = tp[2 * i]; tb[i] = tb[2 * i]; ti[i] = ti[2 * i];
                        end
                ps_b <= tp[0]; bl_b <= tb[0]; dx_b <= 5'(ti[0]) - 5'sd8; dy_b <= dy_a;
            end
        end
    end

    // ---- stage C: the best so far -------------------------------------------------------------------
    logic have;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            c_v <= 1'b0; last_c <= 1'b0; have <= 1'b0; best_ps <= '0; best_score <= '0; best_dx <= '0;
            best_dy <= '0; best_k <= '0; best_used <= '0;
        end else begin
            c_v <= b_v; last_c <= last_b;
            if (go && first && !rd) have <= 1'b0;
            if (b_v && (!have || ps_b > best_ps)) begin
                have <= 1'b1; best_ps <= ps_b; best_score <= bl_b; best_dx <= dx_b; best_dy <= dy_b;
                best_k <= k_q; best_used <= used_q;
            end
        end
    end
    assign done = last_c;
endmodule
