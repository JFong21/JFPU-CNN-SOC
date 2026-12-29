// The ray tracer: a ring of RING = 43 pipeline stages holding 43 threads, one pixel each.
//
// Every clock one thread enters the units at S1 and comes out RING clocks later, so a thread's
// next trip can never start before its last one ended: no hazards, no stalls, and every unit
// is busy every clock (a barrel processor). On each trip a thread does one step (thr_t.op):
//
//   GEN     primary ray of its pixel (rt_gen)
//   TEST    ray vs SPP spheres (rt_sphere) and the floor (rt_plane); nearest hit so far, or
//           for a shadow ray: any hit at all ends the tests
//   SHADE   at the nearest hit: normal, light terms, mirror ray (rt_shade); then a shadow ray
//           towards the sun, unless the surface faces away. No hit: add the sky, pixel done
//   SHADE2  add the hit's colour (rt_light); then trace the mirror ray, or the pixel is done
//
//   S0 (ring register) -> S1 (+ sphere fetch) -> units (40 clocks) -> S41 -> CA (next state)
//   -> S42 -> CB (a finished or empty thread takes the next pixel) -> S0
//
// All units run on every thread every trip; CA keeps the results its op asked for. A finished
// pixel leaves CB to the framebuffer write port (dithered to 4 bits per colour).
module rt_core import rt_pkg::*; #(
    parameter int W   = 320,
    parameter int H   = 240,
    parameter int SPP = 2                  // spheres tested per TEST trip (1 or 2)
)(
    input  logic        clk,
    input  logic        rst_n,
    input  frame_t      fr,
    input  sph_t        sph [N_SPH],
    input  logic        start,             // pulse: render a frame (fr, sph stay still until done)
    output logic        busy,
    output logic        ready,             // ring cleared after reset: start may come
    output logic        fb_we,
    output logic [16:0] fb_addr,           // y * W + x
    output logic [11:0] fb_d,              // RGB444
    output logic [31:0] passes,            // thread steps that did work, last whole frame
    output logic [31:0] frame_clk          // clocks from start to done, last whole frame
);
    localparam int UL   = 40;              // unit latency (rt_shade, the longest)
    localparam int RING = UL + 3;
    localparam int NPIX = W * H;

    thr_t s0, s1, s41, na;
    logic na_done;

    // ---------------- S0 -> S1, sphere fetch (by obj for TEST, by bid for SHADE)
    sph_t st1, st1b, sh1;
    always_ff @(posedge clk) begin
        s1  <= s0;
        st1 <= sph[s0.obj];
        st1b <= sph[3'(s0.obj + 3'd1)];
        sh1 <= sph[(s0.bid >= 4'd2) ? 3'(s0.bid - 4'd2) : 3'd0];
    end
    wire  dir_t tdx = s1.shadow ? fr.lx : s1.dx;
    wire  dir_t tdy = s1.shadow ? fr.ly : s1.dy;
    wire  dir_t tdz = s1.shadow ? fr.lz : s1.dz;

    // ---------------- the units
    dir_t        g_dx, g_dy, g_dz;
    logic [23:0] st_t, pt_t;
    pos_t        h_ox, h_oy, h_oz;
    dir_t        h_rx, h_ry, h_rz;
    logic [16:0] h_diff, h_sp;
    logic [7:0]  h_br, h_bg, h_bb, h_refl, h_spec;
    logic [8:0]  h_fog;
    logic [13:0] h_kr, h_kg, h_kb;
    logic [13:0] l_ir, l_ig, l_ib;
    logic [8:0]  l_wn;
    logic        l_more;

    dir_t        g_dx0, g_dy0, g_dz0;
    logic [23:0] st_t0, pt_t0;
    logic [13:0] l_ir0, l_ig0, l_ib0;
    logic [8:0]  l_wn0;
    logic        l_more0;

    rt_gen #(.W (W), .H (H)) u_gen (.clk, .x (s1.x), .y (s1.y), .fr, .dx (g_dx0), .dy (g_dy0), .dz (g_dz0));
    rt_dly #(54, UL - 24) a_gen (.clk, .d ({g_dx0, g_dy0, g_dz0}), .q ({g_dx, g_dy, g_dz}));

    logic st_in, st_in0, st_inb, st_inb0;
    rt_sphere u_sph (.clk, .ox (s1.ox), .oy (s1.oy), .oz (s1.oz), .dx (tdx), .dy (tdy), .dz (tdz),
                     .cx (st1.cx), .cy (st1.cy), .cz (st1.cz), .r2 (st1.r2), .t (st_t0), .ins (st_in0));
    rt_dly #(25, UL - 35) a_sph (.clk, .d ({st_t0, st_in0}), .q ({st_t, st_in}));

    logic [23:0] st_tb, st_tb0;
    generate
        if (SPP == 2) begin : g_sph2
            rt_sphere u_sph2 (.clk, .ox (s1.ox), .oy (s1.oy), .oz (s1.oz), .dx (tdx), .dy (tdy), .dz (tdz),
                              .cx (st1b.cx), .cy (st1b.cy), .cz (st1b.cz), .r2 (st1b.r2), .t (st_tb0),
                              .ins (st_inb0));
            rt_dly #(25, UL - 35) a_sph2 (.clk, .d ({st_tb0, st_inb0}), .q ({st_tb, st_inb}));
        end else begin : g_sph1
            assign st_tb0 = 24'(TMAX);
            assign st_tb  = 24'(TMAX);
            assign st_inb0 = 1'b0;
            assign st_inb  = 1'b0;
        end
    endgenerate

    rt_plane u_pl (.clk, .oy (s1.oy), .dy (tdy), .t (pt_t0));
    rt_dly #(24, UL - 22) a_pl (.clk, .d (pt_t0), .q (pt_t));

    rt_shade u_sh (.clk, .fr, .ox (s1.ox), .oy (s1.oy), .oz (s1.oz), .dx (s1.dx), .dy (s1.dy), .dz (s1.dz),
                   .t (s1.best), .bid (s1.bid), .ins (s1.ins), .s (sh1), .w (s1.w),
                   .o2x (h_ox), .o2y (h_oy), .o2z (h_oz), .rx (h_rx), .ry (h_ry), .rz (h_rz),
                   .diff (h_diff), .sp (h_sp), .br (h_br), .bg (h_bg), .bb (h_bb), .refl (h_refl),
                   .spec (h_spec), .fog (h_fog), .kr (h_kr), .kg (h_kg), .kb (h_kb));

    rt_light u_li (.clk, .diff (s1.diff), .occ (s1.occ), .sp (s1.sp), .br (s1.br), .bg (s1.bg), .bb (s1.bb),
                   .refl (s1.refl), .spec (s1.spec), .fog (s1.fog), .w (s1.w), .bounce (s1.bounce),
                   .maxb (fr.maxb), .ir (l_ir0), .ig (l_ig0), .ib (l_ib0), .wn (l_wn0), .more (l_more0));
    rt_dly #(52, UL - 16) a_li (.clk, .d ({l_ir0, l_ig0, l_ib0, l_wn0, l_more0}),
                               .q ({l_ir, l_ig, l_ib, l_wn, l_more}));

    // the thread itself waits beside the units
    rt_dly #($bits(thr_t), UL) a_st (.clk, .d (s1), .q (s41));

    // ---------------- CA: next state
    // candidates in the model's order: floor, sphere obj, sphere obj + 1, each kept only if
    // strictly nearer than everything before it; all six comparisons side by side
    wire [4:0] ob    = {2'b00, s41.obj};
    wire [4:0] nobj  = ob + 5'(SPP);
    wire       en0   = ob < {1'b0, fr.nsph};
    wire       en1   = (SPP == 2) && (ob + 5'd1 < {1'b0, fr.nsph});
    wire       last  = nobj >= {1'b0, fr.nsph};
    wire       c_pb  = pt_t < s41.best;
    wire       c_0b  = st_t < s41.best, c_0p = st_t < pt_t;
    wire       c_1b  = st_tb < s41.best, c_1p = st_tb < pt_t, c_10 = st_tb < st_t;
    wire       win0  = en0 && (c_pb ? c_0p : c_0b);                    // sphere obj beats floor/best
    wire       win1  = en1 && (win0 ? c_10 : (c_pb ? c_1p : c_1b));     // sphere obj+1 beats all three
    wire       shit  = (pt_t != 24'(TMAX)) || (en0 && st_t != 24'(TMAX)) || (en1 && st_tb != 24'(TMAX));

    always_ff @(posedge clk) begin
        na      <= s41;
        na_done <= 1'b0;
        if (s41.valid) begin
            case (s41.op)
                OP_GEN: begin
                    na.ox <= fr.cx; na.oy <= fr.cy; na.oz <= fr.cz;
                    na.dx <= g_dx;  na.dy <= g_dy;  na.dz <= g_dz;
                    na.best <= 24'(TMAX); na.bid <= 4'd0; na.ins <= 1'b0; na.obj <= 3'd0;
                    na.op <= OP_TEST; na.shadow <= 1'b0;
                    na.w <= 9'd256; na.ar <= '0; na.ag <= '0; na.ab <= '0; na.bounce <= 2'd0;
                end
                OP_TEST: begin
                    if (!s41.shadow) begin
                        na.best <= win1 ? st_tb : win0 ? st_t : c_pb ? pt_t : s41.best;
                        na.bid  <= win1 ? 4'd3 + 4'(s41.obj) : win0 ? 4'd2 + 4'(s41.obj) : c_pb ? 4'd1 : s41.bid;
                        na.ins <= win1 ? st_inb : win0 ? st_in : c_pb ? 1'b0 : s41.ins;
                        if (last) na.op <= OP_SHADE;
                        else      na.obj <= 3'(nobj);
                    end else if (shit) begin
                        na.occ <= 1'b1; na.op <= OP_SHADE2;
                    end else if (last) begin
                        na.occ <= 1'b0; na.op <= OP_SHADE2;
                    end else begin
                        na.obj <= 3'(nobj);
                    end
                end
                OP_SHADE: begin
                    if (s41.bid == 4'd0) begin
                        na.ar <= s41.ar + h_kr; na.ag <= s41.ag + h_kg; na.ab <= s41.ab + h_kb;
                        na_done <= 1'b1;
                    end else begin
                        na.ox <= h_ox; na.oy <= h_oy; na.oz <= h_oz;
                        na.dx <= h_rx; na.dy <= h_ry; na.dz <= h_rz;
                        na.diff <= h_diff; na.sp <= h_sp;
                        na.br <= h_br; na.bg <= h_bg; na.bb <= h_bb;
                        na.refl <= h_refl; na.spec <= h_spec; na.fog <= h_fog;
                        na.obj <= 3'd0;
                        if (h_diff != 17'd0 && fr.shad) begin
                            na.op <= OP_TEST; na.shadow <= 1'b1;
                        end else begin
                            na.op <= OP_SHADE2; na.occ <= (h_diff == 17'd0);
                        end
                    end
                end
                OP_SHADE2: begin
                    na.ar <= s41.ar + l_ir; na.ag <= s41.ag + l_ig; na.ab <= s41.ab + l_ib;
                    na.w  <= l_wn;
                    if (l_more) begin
                        na.bounce <= s41.bounce + 2'd1;
                        na.op <= OP_TEST; na.shadow <= 1'b0;
                        na.best <= 24'(TMAX); na.bid <= 4'd0; na.ins <= 1'b0; na.obj <= 3'd0;
                    end else begin
                        na_done <= 1'b1;
                    end
                end
            endcase
        end
    end

    // ---------------- CB: hand out pixels, retire finished ones
    logic [8:0]  nx_x;
    logic [7:0]  nx_y;
    logic        disp;                     // pixels left to hand out
    logic [5:0]  init;                     // clears the ring after reset
    logic [16:0] nwr;
    logic [31:0] npass, nclk;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            init <= '0; disp <= 1'b0; busy <= 1'b0; nx_x <= '0; nx_y <= '0; nwr <= '0;
            passes <= '0; frame_clk <= '0; npass <= '0; nclk <= '0;
        end else begin
            if (init != 6'(RING)) init <= init + 6'd1;
            if (start && !busy && ready) begin
                busy <= 1'b1; disp <= 1'b1; nx_x <= '0; nx_y <= '0; nwr <= '0;
                npass <= '0; nclk <= '0;
            end else if (busy) begin
                nclk <= nclk + 32'd1;
                if (na.valid) npass <= npass + 32'd1;
                if (disp && (!na.valid || na_done)) begin
                    if (nx_x == 9'(W - 1)) begin
                        nx_x <= '0;
                        nx_y <= nx_y + 8'd1;
                        if (nx_y == 8'(H - 1)) disp <= 1'b0;
                    end else nx_x <= nx_x + 9'd1;
                end
                if (fb_we) begin
                    nwr <= nwr + 17'd1;
                    if (nwr == 17'(NPIX - 1)) begin
                        busy <= 1'b0;
                        frame_clk <= nclk + 32'd1;
                        passes <= npass + (na.valid ? 32'd1 : 32'd0);
                    end
                end
            end
        end
    end
    assign ready = (init == 6'(RING));

    always_ff @(posedge clk) begin
        s0 <= na;
        if (init != 6'(RING)) s0.valid <= 1'b0;
        else if (busy && disp && (!na.valid || na_done)) begin
            s0.valid <= 1'b1; s0.op <= OP_GEN; s0.x <= nx_x; s0.y <= nx_y;
        end else if (na_done) s0.valid <= 1'b0;
    end

    // ---------------- framebuffer write: saturate to 8 bits, ordered dither to 4
    logic        w1_v;
    logic [8:0]  w1_x;
    logic [7:0]  w1_y;
    logic [7:0]  w1_c [3];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) w1_v <= 1'b0;
        else        w1_v <= na_done;
    end
    function automatic logic [7:0] sat8(input logic [13:0] a);
        return (a[13:4] > 10'd255) ? 8'd255 : a[11:4];
    endfunction
    always_ff @(posedge clk) begin
        w1_x <= na.x;
        w1_y <= na.y;
        w1_c[0] <= sat8(na.ar); w1_c[1] <= sat8(na.ag); w1_c[2] <= sat8(na.ab);
    end
    wire [3:0] bay = BAYER[{w1_y[1:0], w1_x[1:0]}];
    function automatic logic [3:0] dith(input logic [7:0] c, input logic [3:0] b);
        logic [8:0] s;
        s = 9'(c) + 9'(b);
        return (s[8:4] > 5'd15) ? 4'd15 : s[7:4];
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) fb_we <= 1'b0;
        else        fb_we <= w1_v;
    end
    always_ff @(posedge clk) begin
        fb_addr <= 17'(w1_y * 17'(W)) + 17'(w1_x);
        fb_d    <= {dith(w1_c[0], bay), dith(w1_c[1], bay), dith(w1_c[2], bay)};
    end
endmodule
