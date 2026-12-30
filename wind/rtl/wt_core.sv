// Lattice Boltzmann wind tunnel solver: one cell per enabled clock, forever, no CPU. Bit for bit
// wt_model.step (see there for the physics and the number format).
//
// The lattice (9 x 16 bits per cell, post-collision) lives in one RAM, read and written in place:
// cells are read in raster order, and a cell's new value is written W + 25 clocks after it was
// read, when every neighbour that needs its old value already has it in a delay line:
//
//   read (address r) --2--> s0 s1 s2 --[RAM delay W-2]--> m0 m1 m2 --[RAM delay W-2]--> o0 o1 o2
//                            row below                    this row (m1 = centre)       row above
//
// When the centre is at m1 every population it streams in is in one of the 9 taps (only 3 of 9
// populations go through the second delay). Gather picks them with the boundary rules, wt_collide
// relaxes them (20 stages), and the result is written back. Steps follow each other without a
// gap: the reads of step n+1 start while the last row of step n is still in the pipeline.
//
// Then the picture: speed sqrt(jx^2 + jy^2) (9-stage root) and the curl of the momentum (a second,
// 2-row stencil), written to the display RAM as {solid, speed index, vorticity}.
//
// Settings are taken when a step's first cell is read, into one of two banks (by the step's
// parity); every stage uses the bank of the cell it holds, so a step uses one set of settings
// throughout. hold stops the solver after the next step's last read (held); a mask edit made
// while held applies to whole steps. W and H are powers of 2, W >= 8, 4 <= H <= 128.
module wt_core #(
    parameter int W = 256,
    parameter int H = 64
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        hold,
    output logic        held,
    input  logic [17:0] ju,               // inflow momentum (2^-17), peak of the parabola if parab
    input  logic [15:0] om,               // omega = 1/tau, Q.14
    input  logic        parab,            // parabolic inflow profile
    input  logic        reinit_req,       // next step: every cell to the inflow equilibrium
    output logic        reinit_ack,       // pulse: the request was taken
    input  logic [2:0]  gain,             // picture gain
    input  logic                  mw_en,  // mask write (solid cells)
    input  logic [$clog2(W*H)-1:0] mw_addr,
    input  logic                  mw_d,
    output logic                  dw_en,  // display write: {solid, speed 8, vorticity 8}
    output logic [$clog2(W*H)-1:0] dw_addr,
    output logic [16:0]           dw_d,
    output logic [31:0] steps
);
    localparam int N  = W * H;
    localparam int AW = $clog2(N);
    localparam int XW = $clog2(W), YW = $clog2(H);
    localparam int LH = $clog2(H);
    localparam int OFF_C  = W + 3;        // centre at m1
    localparam int OFF_J  = W - 3;        // inflow momentum pipeline (6 stages) feeding the centre
    localparam int OFF_WR = W + 24;       // wt_collide's output (C0 = centre + 1, latency 20)
    localparam int OFF_E0 = OFF_WR + 10;  // picture stencil's newest cell (1 + 9-stage root)
    localparam int OFF_B  = OFF_E0 + W;   // picture stencil's centre
    initial assert (W >= 8 && H >= 4 && H <= 128 && (1 << XW) == W && (1 << YW) == H) else $fatal(1, "wt_core: grid");  // H <= 128: the inflow parabola in Q.15

    // ---------------- hold, step count, settings banks
    logic ce;
    logic [XW-1:0] xr;
    logic [YW-1:0] yr;
    logic          parr, liver, lastr;
    // The clock enable reaches ~13k flops and ~85 BRAMs: one copy of !held per block (kept apart
    // so synthesis doesn't merge them back into one net), each cloned further by max_fanout.
    wire held_nx = held ? hold : (lastr && hold);
    (* keep = "true", max_fanout = 48 *) logic ce_r, ce_w, ce_c, ce_k, ce_s, ce_d;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {ce_r, ce_w, ce_c, ce_k, ce_s, ce_d} <= '0;
        else        {ce_r, ce_w, ce_c, ce_k, ce_s, ce_d} <= {6{!held_nx}};
    assign ce = ce_r;
    wt_pos #(.W (W), .H (H), .OFF (0)) u_pr (.clk, .rst_n, .ce, .x (xr), .y (yr), .par (parr), .live (liver), .last (lastr));

    typedef struct packed {
        logic [17:0] ju;
        logic [15:0] om;
        logic        parab;
        logic        reinit;
        logic [2:0]  gain;
    } set_t;
    set_t bank [2];
    wire first = (xr == '0) && (yr == '0);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            held <= 1'b1; steps <= '0; reinit_ack <= 1'b0;
            bank[0] <= '0; bank[1] <= '0;
        end else begin
            reinit_ack <= 1'b0;
            held <= held_nx;
            if (ce && lastr) steps <= steps + 1'b1;
            if (ce && first) begin
                bank[parr] <= '{ju: ju, om: om, parab: parab, reinit: reinit_req, gain: gain};
                reinit_ack <= reinit_req;
            end
        end
    end

    // ---------------- lattice and mask RAMs
    logic [143:0] lat_rd, lat_wd;
    logic         msk_rd;
    logic [XW-1:0] xw;
    logic [YW-1:0] yw;
    logic          parw, livew, lastw;
    wt_pos #(.W (W), .H (H), .OFF (OFF_WR)) u_pw (.clk, .rst_n, .ce (ce_w), .x (xw), .y (yw), .par (parw), .live (livew), .last (lastw));
    wt_ram #(.WD (144), .DEPTH (N)) u_lat (.clk, .we (ce_w && livew), .waddr ({yw, xw}), .wd (lat_wd),
                                           .re (ce), .raddr ({yr, xr}), .rd (lat_rd));
    wt_ram #(.WD (1), .DEPTH (N)) u_msk (.clk, .we (mw_en), .waddr (mw_addr), .wd (mw_d),
                                         .re (ce), .raddr ({yr, xr}), .rd (msk_rd));

    // ---------------- stencil taps: {mask, D8..D0}
    logic [144:0] s0, s1, s2, m0, m1, m2;
    logic [48:0]  o0, o1, o2;            // {mask, D8, D7, D4}
    assign s0 = {msk_rd, lat_rd};
    always_ff @(posedge clk) if (ce) begin
        s1 <= s0; s2 <= s1;
        m1 <= m0; m2 <= m1;
        o1 <= o0; o2 <= o1;
    end
    wt_delay #(.WD (145), .K (W - 2)) u_dl1 (.clk, .ce (ce_c), .din (s2), .dout (m0));
    wt_delay #(.WD (49), .K (W - 2)) u_dl2 (.clk, .ce (ce_c), .din ({m2[144], m2[143:128], m2[127:112], m2[79:64]}), .dout (o0));

    function automatic logic signed [15:0] dd(input logic [144:0] wd, input int i);
        return wd[16*i +: 16];
    endfunction

    // ---------------- inflow momentum of the centre's row: ju * (2y+1)(2H-1-2y) / H^2
    logic [XW-1:0] xj;
    logic [YW-1:0] yj;
    logic          parj, livej, lastj;
    wt_pos #(.W (W), .H (H), .OFF (OFF_J)) u_pj (.clk, .rst_n, .ce (ce_c), .x (xj), .y (yj), .par (parj), .live (livej), .last (lastj));
    logic [YW+1:0]  pa, pb;
    logic [2*YW+3:0] pp;
    logic [15:0]    pq;
    logic [17:0]    ju1, ju5;
    logic           pr1, pr5;
    logic [33:0]    pm, pp5;
    logic signed [17:0] jin;
    always_ff @(posedge clk) if (ce_c) begin
        pa  <= {yj, 1'b1};                                     // J1
        pb  <= (YW+2)'(2 * H - 1) - {yj, 1'b0};
        ju1 <= bank[parj].ju;
        pr1 <= bank[parj].parab;
        pp  <= pa * pb;                                        // J2
        pq  <= 16'(pp) << (15 - 2 * LH);                       // J3
        pm  <= ju5x * pq;                                      // J4 (ju5x: ju of the cell at J3)
        pp5 <= pm;                                             // J5
        jin <= pr5 ? 18'((pp5 + 34'd16384) >> 15) : ju5;       // J6
    end
    logic [17:0] ju5x;
    wt_dly #(.WD (18), .N (2)) d_ju3 (.clk, .ce (ce_c), .d (ju1), .q (ju5x));
    wt_dly #(.WD (19), .N (4)) d_ju5 (.clk, .ce (ce_c), .d ({pr1, ju1}), .q ({pr5, ju5}));

    // ---------------- gather (centre at m1) -> C0
    logic [XW-1:0] xc;
    logic [YW-1:0] yc;
    logic          parc, livec, lastc;
    wt_pos #(.W (W), .H (H), .OFF (OFF_C)) u_pc (.clk, .rst_n, .ce (ce_c), .x (xc), .y (yc), .par (parc), .live (livec), .last (lastc));
    localparam int OPP [9] = '{0, 3, 4, 1, 2, 7, 8, 5, 6};
    logic signed [15:0] fin [9];
    logic               solid0, inl0, outl0;
    logic [15:0]        om0;
    logic signed [17:0] jin0;
    always_ff @(posedge clk) if (ce_c) begin
        logic x0, xe, yt, ybt, rein;
        logic [8:0]  bounce;
        logic signed [15:0] src [9];
        x0 = (xc == '0);
        xe = (xc == XW'(W - 1));
        yt = (yc == '0);
        ybt = (yc == YW'(H - 1));
        rein = bank[parc].reinit;
        bounce[0] = 1'b0;
        // source of each direction (clamped at the left and right edges), and whether it bounces
        src[1] = x0 ? dd(m1, 1) : dd(m2, 1);           bounce[1] = x0 ? m1[144] : m2[144];
        src[2] = dd(s1, 2);                            bounce[2] = ybt | s1[144];
        src[3] = xe ? dd(m1, 3) : dd(m0, 3);           bounce[3] = xe ? m1[144] : m0[144];
        src[4] = o1[15:0];                             bounce[4] = yt | o1[48];
        src[5] = x0 ? dd(s1, 5) : dd(s2, 5);           bounce[5] = ybt | (x0 ? s1[144] : s2[144]);
        src[6] = xe ? dd(s1, 6) : dd(s0, 6);           bounce[6] = ybt | (xe ? s1[144] : s0[144]);
        src[7] = xe ? o1[31:16] : o0[31:16];           bounce[7] = yt | (xe ? o1[48] : o0[48]);
        src[8] = x0 ? o1[47:32] : o2[47:32];           bounce[8] = yt | (x0 ? o1[48] : o2[48]);
        fin[0] <= dd(m1, 0);
        for (int i = 1; i < 9; i++) fin[i] <= bounce[i] ? dd(m1, OPP[i]) : src[i];
        solid0 <= m1[144];
        inl0   <= x0 | rein;
        outl0  <= xe | rein;
        om0    <= (x0 | xe | rein) ? 16'd16384 : bank[parc].om;
        jin0   <= jin;
    end

    // ---------------- collision -> lattice write
    logic signed [15:0] dn [9];
    logic               solid_w;
    logic signed [17:0] jx_w, jy_w;
    logic [35:0]        usq_w;
    logic               tag_o;
    wt_collide #(.TW (1)) u_col (.clk, .ce (ce_k), .fin, .solid (solid0), .inl (inl0), .outl (outl0), .om (om0), .jin (jin0),
        .ti (1'b0), .dn, .solid_o (solid_w), .jx_o (jx_w), .jy_o (jy_w), .usq_o (usq_w), .to (tag_o));
    for (genvar i = 0; i < 9; i++) begin : g_wd
        assign lat_wd[16*i +: 16] = dn[i];
    end

    // ---------------- picture: speed index (root), then the curl stencil
    logic [15:0] v16;
    logic [32:0] t1;
    always_ff @(posedge clk) if (ce_s) begin
        logic [35:0] sh;
        sh  = usq_w >> (5'd20 - {bank[parw].gain, 1'b0});
        v16 <= (sh > 36'd65535) ? 16'hffff : sh[15:0];
        t1  <= {solid_w, 16'(jx_w >>> 2), 16'(jy_w >>> 2)};
    end
    logic [7:0]  sidx;
    logic [32:0] t10;
    wt_isqrt #(.TW (33)) u_sq (.clk, .ce (ce_s), .a (v16), .ti (t1), .r (sidx), .to (t10));
    logic [40:0] e0, sa, sb, sc;                 // {solid, speed, jx/4, jy/4}
    logic [15:0] g;                              // jx/4 two rows up
    assign e0 = {t10[32], sidx, t10[31:0]};
    wt_delay #(.WD (41), .K (W - 1)) u_dl3 (.clk, .ce (ce_s), .din (e0), .dout (sa));
    always_ff @(posedge clk) if (ce_s) begin sb <= sa; sc <= sb; end
    wt_delay #(.WD (16), .K (W - 1)) u_dl4 (.clk, .ce (ce_s), .din (sc[31:16]), .dout (g));

    logic [XW-1:0] xb;
    logic [YW-1:0] yb;
    logic          parb, liveb, lastb;
    wt_pos #(.W (W), .H (H), .OFF (OFF_B)) u_pb (.clk, .rst_n, .ce (ce_d), .x (xb), .y (yb), .par (parb), .live (liveb), .last (lastb));
    logic signed [17:0] vort;
    logic               edg, solid_f, live_f;
    logic [7:0]         sidx_f;
    logic [3:0]         wsh_f;
    logic [AW-1:0]      addr_f;
    always_ff @(posedge clk) if (ce_d) begin
        vort    <= (18'($signed(sa[15:0])) - 18'($signed(sc[15:0]))) - (18'($signed(e0[31:16])) - 18'($signed(g)));
        edg     <= (xb == '0) || (xb == XW'(W - 1)) || (yb == '0) || (yb == YW'(H - 1));
        solid_f <= sb[40];
        sidx_f  <= sb[39:32];
        wsh_f   <= 4'd8 - 4'(bank[parb].gain);
        addr_f  <= {yb, xb};
        live_f  <= liveb;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dw_en <= 1'b0; dw_addr <= '0; dw_d <= '0;
        end else begin
            dw_en <= ce_d && live_f;
            if (ce_d) begin
                logic signed [17:0] v;
                logic [7:0] vi;
                v  = vort >>> wsh_f;
                vi = edg ? 8'd0 : (v > 18'sd127) ? 8'd127 : (v < -18'sd128) ? 8'h80 : v[7:0];
                dw_addr <= addr_f;
                dw_d    <= {solid_f, sidx_f, vi};
            end
        end
    end
endmodule
