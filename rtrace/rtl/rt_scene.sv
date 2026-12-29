// Scene and camera registers, and the once-per-frame setup (rt_model.update_camera, animate
// and basis, in that order). Setup takes ~110 clocks with one shared multiplier: nothing here
// is speed-critical, the frame itself takes ~2 million clocks.
//
//   1. move the camera by the keys held, n vsyncs' worth (n = vsyncs since the last frame);
//      steps use the old heading; position clamped to the world box, pitch to +-56 degrees
//   2. animate: sphere 5 orbits the mirror sphere, sphere 4 bounces (by the vsync count)
//   3. camera vectors: forward, and right / up scaled to half a pixel on the image plane
//
// cfg_* writes the scene from a testbench (or anything else) between frames:
//   0x00 + 8k + f  sphere k field f: 0 cx, 1 cy, 2 cz (Q.12), 3 r^2 (Q.12), 4 1/r (Q.16),
//                  5 colour 0xRRGGBB, 6 reflectivity, 7 specular
//   0x40 spheres in use   0x41..0x43 sun direction x y z (unit, Q.16)
//   0x44 / 0x45 floor colours   0x46 floor reflectivity
//   0x48..0x4a camera x y z (Q.12)   0x4b yaw   0x4c pitch   (angles: 1024 per turn)
module rt_scene import rt_pkg::*; #(
    parameter int PIXH = PIXH_320          // half-pixel step, Q.24 (rt_model.pixh(W))
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        setup,             // pulse: prepare the next frame
    output logic        setup_busy,
    input  logic [10:0] keys,              // held: fwd back left right yl yr pu pd up down home
    input  logic [3:0]  nv,                // vsyncs since the last setup
    input  logic [9:0]  phase,             // animation clock (vsyncs)
    input  logic        anim,              // animate spheres 4 and 5
    input  logic [1:0]  maxb,
    input  logic        shad,
    input  logic        cfg_we,
    input  logic [7:0]  cfg_addr,
    input  logic [31:0] cfg_d,
    output frame_t      fr,
    output sph_t        sph [N_SPH],
    output logic [9:0]  yaw,
    output logic signed [9:0] pitch
);
    localparam logic [10:0] K_FWD = 11'd1, K_BACK = 11'd2, K_LEFT = 11'd4, K_RIGHT = 11'd8,
        K_YL = 11'd16, K_YR = 11'd32, K_PU = 11'd64, K_PD = 11'd128, K_UP = 11'd256,
        K_DOWN = 11'd512, K_HOME = 11'd1024;

    // ---------------- sine table (registered ROM, 2 clocks from angle to value)
    logic [9:0]         rom_a;
    logic signed [17:0] rom_q;
    always_ff @(posedge clk) rom_q <= rt_sin(rom_a);

    // ---------------- the shared multiplier: (ma * mb) >>> 16, 3 clocks
    logic signed [24:0] ma;
    logic signed [17:0] mb;
    logic signed [42:0] mp1, mp2;
    always_ff @(posedge clk) begin
        mp1 <= ma * mb;
        mp2 <= mp1;
    end
    wire signed [24:0] m16 = 25'(mp2 >>> 16);
    wire signed [24:0] m0  = 25'(mp2);

    typedef enum logic [4:0] {
        S_IDLE, S_TB0, S_FXS, S_FZS, S_SUM, S_DX, S_DZ, S_DY, S_POS, S_TB1, S_ORX, S_ORZ, S_BNC,
        S_TB2, S_FX, S_FZ, S_UX0, S_UZ0, S_RX, S_RZ, S_UX, S_UY, S_UZ, S_END
    } st_t;
    st_t st;
    logic [2:0] k;

    logic signed [17:0] sy, cy, sp, cp, ca, sa, sb;
    logic signed [24:0] fxs, fzs, mx, mz, my, ddx, ddz, ddy, ux0, uz0;
    logic [10:0]        kh;
    logic [3:0]         n;
    logic [9:0]         ph;
    logic [9:0]         dyaw;
    logic signed [11:0] pitn;

    function automatic logic signed [24:0] sel(input logic signed [1:0] m, input logic signed [24:0] v);
        return (m > 0) ? v : (m < 0) ? -v : 25'sd0;
    endfunction
    function automatic logic signed [1:0] dir(input logic p, input logic q);
        return 2'(signed'({1'b0, p})) - 2'(signed'({1'b0, q}));
    endfunction
    function automatic pos_t clampp(input logic signed [25:0] v, input int lo, input int hi);
        return (v < 26'(lo)) ? 24'(lo) : (v > 26'(hi)) ? 24'(hi) : 24'(v);
    endfunction

    wire signed [1:0] mvf = dir(kh[0], kh[1]), mvs = dir(kh[3], kh[2]), mvy = dir(kh[8], kh[9]);
    wire signed [1:0] myaw = dir(kh[5], kh[4]), mpit = dir(kh[6], kh[7]);
    wire signed [7:0] n3 = 8'(signed'({1'b0, n})) * 8'sd3;
    wire signed [7:0] n2 = 8'(signed'({1'b0, n})) * 8'sd2;
    wire signed [11:0] pit_n = 12'(pitch) + 12'(sel(mpit, 25'(n2)));

    // ---------------- registers + setup sequence
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; k <= '0; rom_a <= '0; ma <= '0; mb <= '0;
            for (int i = 0; i < N_SPH; i++) begin
                sph[i].cx <= SPH0_CX[i]; sph[i].cy <= SPH0_CY[i]; sph[i].cz <= SPH0_CZ[i];
                sph[i].r2 <= SPH0_R2[i]; sph[i].ir <= SPH0_IR[i]; sph[i].col <= SPH0_COL[i];
                sph[i].refl <= SPH0_REFL[i]; sph[i].spec <= SPH0_SPEC[i];
            end
            fr <= '0;
            fr.nsph <= 4'(N_SPH);
            fr.lx <= LIGHT0_X; fr.ly <= LIGHT0_Y; fr.lz <= LIGHT0_Z;
            fr.pc0 <= PLANE0_C0; fr.pc1 <= PLANE0_C1; fr.prefl <= PLANE0_REFL;
            fr.cx <= CAM0_X; fr.cy <= CAM0_Y; fr.cz <= CAM0_Z;
            yaw <= '0; pitch <= '0;
            sy <= '0; cy <= '0; sp <= '0; cp <= '0; ca <= '0; sa <= '0; sb <= '0;
            fxs <= '0; fzs <= '0; mx <= '0; mz <= '0; my <= '0; ddx <= '0; ddz <= '0; ddy <= '0;
            ux0 <= '0; uz0 <= '0; kh <= '0; n <= '0; ph <= '0; dyaw <= '0; pitn <= '0;
        end else begin
            k <= k + 3'd1;
            case (st)
                S_IDLE: begin
                    k <= '0;
                    if (cfg_we) begin
                        if (cfg_addr < 8'h40) begin
                            case (cfg_addr[2:0])
                                3'd0: sph[cfg_addr[5:3]].cx   <= cfg_d[23:0];
                                3'd1: sph[cfg_addr[5:3]].cy   <= cfg_d[23:0];
                                3'd2: sph[cfg_addr[5:3]].cz   <= cfg_d[23:0];
                                3'd3: sph[cfg_addr[5:3]].r2   <= cfg_d[20:0];
                                3'd4: sph[cfg_addr[5:3]].ir   <= cfg_d[17:0];
                                3'd5: sph[cfg_addr[5:3]].col  <= cfg_d[23:0];
                                3'd6: sph[cfg_addr[5:3]].refl <= cfg_d[7:0];
                                3'd7: sph[cfg_addr[5:3]].spec <= cfg_d[7:0];
                            endcase
                        end else begin
                            case (cfg_addr)
                                8'h40: fr.nsph  <= cfg_d[3:0];
                                8'h41: fr.lx    <= cfg_d[17:0];
                                8'h42: fr.ly    <= cfg_d[17:0];
                                8'h43: fr.lz    <= cfg_d[17:0];
                                8'h44: fr.pc0   <= cfg_d[23:0];
                                8'h45: fr.pc1   <= cfg_d[23:0];
                                8'h46: fr.prefl <= cfg_d[7:0];
                                8'h48: fr.cx    <= cfg_d[23:0];
                                8'h49: fr.cy    <= cfg_d[23:0];
                                8'h4a: fr.cz    <= cfg_d[23:0];
                                8'h4b: yaw      <= cfg_d[9:0];
                                8'h4c: pitch    <= cfg_d[9:0];
                                default: ;
                            endcase
                        end
                    end
                    if (setup) begin
                        st <= S_TB0; kh <= keys; n <= nv; ph <= phase;
                        fr.maxb <= maxb; fr.shad <= shad;
                    end
                end
                // ---- 1. camera move (old heading)
                S_TB0: begin
                    rom_a <= (k == 3'd0) ? yaw : yaw + 10'd256;
                    if (k == 3'd2) sy <= rom_q;
                    if (k == 3'd3) begin cy <= rom_q; st <= S_FXS; k <= '0; end
                end
                S_FXS: begin
                    ma <= 25'(sy); mb <= 18'(SPEED);
                    if (k == 3'd4) begin fxs <= m16; st <= S_FZS; k <= '0; end
                end
                S_FZS: begin
                    ma <= 25'(cy); mb <= 18'(SPEED);
                    if (k == 3'd4) begin fzs <= m16; st <= S_SUM; k <= '0; end
                end
                S_SUM: begin
                    mx <= sel(mvf, fxs) + sel(mvs, fzs);
                    mz <= sel(mvf, fzs) - sel(mvs, fxs);
                    my <= sel(mvy, 25'(SPEED));
                    dyaw <= 10'(sel(myaw, 25'(n3)));
                    pitn <= pit_n;
                    st <= S_DX; k <= '0;
                end
                S_DX: begin
                    ma <= mx; mb <= 18'(n);
                    if (k == 3'd4) begin ddx <= m0; st <= S_DZ; k <= '0; end
                end
                S_DZ: begin
                    ma <= mz; mb <= 18'(n);
                    if (k == 3'd4) begin ddz <= m0; st <= S_DY; k <= '0; end
                end
                S_DY: begin
                    ma <= my; mb <= 18'(n);
                    if (k == 3'd4) begin ddy <= m0; st <= S_POS; k <= '0; end
                end
                S_POS: begin
                    if (kh[10]) begin
                        fr.cx <= CAM0_X; fr.cy <= CAM0_Y; fr.cz <= CAM0_Z; yaw <= '0; pitch <= '0;
                    end else begin
                        fr.cx <= clampp(26'(fr.cx) + 26'(ddx), -WORLD, WORLD);
                        fr.cz <= clampp(26'(fr.cz) + 26'(ddz), -WORLD, WORLD);
                        fr.cy <= clampp(26'(fr.cy) + 26'(ddy), CAM_YMIN, CAM_YMAX);
                        yaw   <= yaw + dyaw;
                        pitch <= (pitn > 12'sd160) ? 10'sd160 : (pitn < -12'sd160) ? -10'sd160 : 10'(pitn);
                    end
                    st <= anim ? S_TB1 : S_TB2; k <= '0;
                end
                // ---- 2. animation
                S_TB1: begin
                    rom_a <= (k == 3'd0) ? 10'(ph * 10'd3) + 10'd256 : (k == 3'd1) ? 10'(ph * 10'd3) : {1'b0, 9'(ph * 10'd5)};
                    if (k == 3'd2) ca <= rom_q;
                    if (k == 3'd3) sa <= rom_q;
                    if (k == 3'd4) begin sb <= rom_q; st <= S_ORX; k <= '0; end
                end
                S_ORX: begin
                    ma <= 25'(ORB_R); mb <= ca;
                    if (k == 3'd4) begin sph[5].cx <= 24'(ORB_CX) + 24'(m16); sph[5].cy <= 24'(ORB_Y); st <= S_ORZ; k <= '0; end
                end
                S_ORZ: begin
                    ma <= 25'(ORB_R); mb <= sa;
                    if (k == 3'd4) begin sph[5].cz <= 24'(ORB_CZ) + 24'(m16); st <= S_BNC; k <= '0; end
                end
                S_BNC: begin
                    ma <= 25'(BOUNCE_H); mb <= sb;
                    if (k == 3'd4) begin sph[4].cy <= 24'(BOUNCE_Y0) + 24'(m16); st <= S_TB2; k <= '0; end
                end
                // ---- 3. camera vectors (new heading)
                S_TB2: begin
                    rom_a <= (k == 3'd0) ? yaw : (k == 3'd1) ? yaw + 10'd256 : (k == 3'd2) ? pitch : pitch + 10'd256;
                    if (k == 3'd2) sy <= rom_q;
                    if (k == 3'd3) cy <= rom_q;
                    if (k == 3'd4) sp <= rom_q;
                    if (k == 3'd5) begin cp <= rom_q; st <= S_FX; k <= '0; end
                end
                S_FX: begin
                    ma <= 25'(sy); mb <= cp;
                    if (k == 3'd4) begin fr.fx <= 18'(m16); fr.fy <= sp; st <= S_FZ; k <= '0; end
                end
                S_FZ: begin
                    ma <= 25'(cy); mb <= cp;
                    if (k == 3'd4) begin fr.fz <= 18'(m16); st <= S_UX0; k <= '0; end
                end
                S_UX0: begin
                    ma <= -25'(sy); mb <= sp;
                    if (k == 3'd4) begin ux0 <= m16; st <= S_UZ0; k <= '0; end
                end
                S_UZ0: begin
                    ma <= -25'(cy); mb <= sp;
                    if (k == 3'd4) begin uz0 <= m16; st <= S_RX; k <= '0; end
                end
                S_RX: begin
                    ma <= 25'(cy); mb <= 18'(PIXH);
                    if (k == 3'd4) begin fr.rx <= 18'(m16); fr.ry <= '0; st <= S_RZ; k <= '0; end
                end
                S_RZ: begin
                    ma <= -25'(sy); mb <= 18'(PIXH);
                    if (k == 3'd4) begin fr.rz <= 18'(m16); st <= S_UX; k <= '0; end
                end
                S_UX: begin
                    ma <= ux0; mb <= 18'(PIXH);
                    if (k == 3'd4) begin fr.ux <= 18'(m16); st <= S_UY; k <= '0; end
                end
                S_UY: begin
                    ma <= 25'(cp); mb <= 18'(PIXH);
                    if (k == 3'd4) begin fr.uy <= 18'(m16); st <= S_UZ; k <= '0; end
                end
                S_UZ: begin
                    ma <= uz0; mb <= 18'(PIXH);
                    if (k == 3'd4) begin fr.uz <= 18'(m16); st <= S_END; k <= '0; end
                end
                default: st <= S_IDLE;
            endcase
        end
    end
    assign setup_busy = (st != S_IDLE) || setup;
endmodule
