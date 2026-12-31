// The galaxy simulator's 100 MHz side: the engine, the view, the renderer, the framebuffer and the
// VGA, and the controller between them, the keyboard and the network side (docs/learn/87).
//
// Commands come from gx_udp (the 50 MHz network side) as a toggle: cmd_t differs from cmd_a while
// one waits; its fields hold still until cmd_a catches up. Both clocks come from one MMCM (the
// 50 MHz edges are every other 100 MHz edge), so the toggles need no synchronizers: Vivado times
// the paths between the two clocks like any other.
//   OP_LOAD / OP_DUMP / OP_SETN   the engine, between steps (cmd_q: the star read back)
//   OP_CFG, OP_VIEW, OP_GO        taken at once
//   OP_PAUSE                      answered once the engine is between steps
//   OP_STEP n                     run n steps, then stop (done_t toggles when they are done)
// Keys (gx_keys): Space run/pause, [ ] time step, , . steps a frame cap, T trails, Home view.
// A frame: the VGA's blanking moves the view (held keys), gx_view works out the projection, the
// renderer draws the next whole pass of stars. Steps a frame: at most cfg.spf (0: as fast as the
// engine goes).
module gx_core import gx_pkg::*; #(
    parameter int P = 32,
    parameter int SEC = 100_000_000        // clocks a second (steps per second)
)(
    input  logic        clk,
    input  logic        rst_n,
    // commands
    input  logic        cmd_t,
    input  op_t         cmd_op,
    input  logic [IW-1:0] cmd_i,
    input  logic [15:0] cmd_n,
    input  rec_t        cmd_rec,
    input  cfg_t        cmd_cfg,
    input  view_t       cmd_view,
    output logic        cmd_a,
    output rec_t        cmd_q,
    output logic        done_t,
    // keyboard bytes (sy_ps2)
    input  logic        kb_v,
    input  logic [7:0]  kb_d,
    input  logic        kb_err,
    // VGA
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs,
    // status
    output cfg_t        cfg,
    output view_t       view,
    output logic        run,
    output logic        stepping,
    output logic [31:0] steps,
    output logic [31:0] step_clk,
    output logic [NW-1:0] n,
    output logic [31:0] sps,               // steps in the last whole second
    output logic [31:0] frames,            // star passes drawn
    output logic [31:0] loaded,            // stars loaded
    output logic [9:0]  held
);
    // ---- keyboard ---------------------------------------------------------------------------
    logic [6:0] hit;
    gx_keys u_keys (.clk, .rst_n, .byte_v (kb_v), .byte_d (kb_d), .err (kb_err), .held, .hit);

    // ---- the controller ----------------------------------------------------------------------
    localparam logic [7:0] SPF [9] = '{8'd1, 8'd2, 8'd4, 8'd8, 8'd16, 8'd32, 8'd64, 8'd128, 8'd0};
    logic        pend, svc_req, svc_ack, step_done, vblank, view_set;
    logic [15:0] left;                     // steps still to run for OP_STEP
    logic [7:0]  spf_cnt;
    rec_t        svc_q;
    assign pend = cmd_t != cmd_a;
    wire is_svc = cmd_op == OP_LOAD || cmd_op == OP_DUMP || cmd_op == OP_SETN;
    assign svc_req = pend && is_svc;
    wire want = (run || left != '0) && (cfg.spf == '0 || spf_cnt < cfg.spf);

    function automatic logic [3:0] spf_idx(input logic [7:0] s);
        for (int i = 0; i < 9; i++) if (SPF[i] == s) return 4'(i);
        return 4'd8;
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cmd_a <= 1'b0; cmd_q <= '0; done_t <= 1'b0; cfg <= CFG_DEF; run <= 1'b0; left <= '0;
            spf_cnt <= '0; loaded <= '0; view_set <= 1'b0;
        end else begin
            view_set <= 1'b0;
            if (vblank) spf_cnt <= '0;
            else if (step_done && spf_cnt != 8'hFF) spf_cnt <= spf_cnt + 1'b1;
            if (step_done && left != '0) begin
                left <= left - 1'b1;
                if (left == 16'd1) done_t <= !done_t;
            end
            if (pend) begin
                case (cmd_op)
                    OP_LOAD, OP_DUMP, OP_SETN: if (svc_ack) begin
                        cmd_a <= cmd_t; cmd_q <= svc_q;
                        if (cmd_op == OP_LOAD) loaded <= loaded + 1'b1;
                    end
                    OP_CFG:   begin cfg <= cmd_cfg; cmd_a <= cmd_t; end
                    OP_VIEW:  begin view_set <= 1'b1; cmd_a <= cmd_t; end
                    OP_GO:    begin run <= 1'b1; cmd_a <= cmd_t; end
                    OP_PAUSE: begin
                        run <= 1'b0; left <= '0;
                        if (!stepping) cmd_a <= cmd_t;
                    end
                    OP_STEP:  begin
                        left <= cmd_n;
                        if (cmd_n == '0) done_t <= !done_t;
                        cmd_a <= cmd_t;
                    end
                    default:  cmd_a <= cmd_t;
                endcase
            end
            // keys
            if (hit[0]) run <= !run;
            if (hit[3] && cfg.k != 3'd7) cfg.k <= cfg.k + 1'b1;
            if (hit[4] && cfg.k != 3'd0) cfg.k <= cfg.k - 1'b1;
            if (hit[5]) begin
                automatic logic [3:0] i = spf_idx(cfg.spf);
                cfg.spf <= SPF[(i == 4'd0) ? 0 : int'(i) - 1];
            end
            if (hit[6]) begin
                automatic logic [3:0] i = spf_idx(cfg.spf);
                cfg.spf <= SPF[(i == 4'd8) ? 8 : int'(i) + 1];
            end
        end
    end

    // ---- the engine -----------------------------------------------------------------------------
    jb_t rs;
    gx_engine #(.P (P)) u_engine (
        .clk, .rst_n, .cfg, .want_step (want), .step_done, .stepping, .steps, .step_clk, .n,
        .svc_req, .svc_op (cmd_op), .svc_i (cmd_i), .svc_n (NW'(cmd_n)), .svc_rec (cmd_rec),
        .svc_ack, .svc_q, .rs
    );

    // steps per second
    localparam int SW = $clog2(SEC + 1);
    logic [SW-1:0] sec;
    logic [31:0]   scnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sec <= '0; scnt <= '0; sps <= '0;
        end else if (sec == SW'(SEC - 1)) begin
            sec <= '0; sps <= scnt + 32'(step_done); scnt <= '0;
        end else begin
            sec <= sec + 1'b1;
            if (step_done) scnt <= scnt + 1'b1;
        end
    end

    // ---- view, renderer, picture ------------------------------------------------------------------
    logic signed [24:0] r00, r01, r10, r11, r12;
    logic signed [42:0] ou, ov;
    logic        mat_ok, rbusy, fbw_we, fba_we;
    logic [16:0] fbw_addr, fba_addr;
    logic [5:0]  fbw_d, fba_d, fba_q;
    gx_view u_view (
        .clk, .rst_n, .frame (vblank), .held, .set (view_set), .v_in (cmd_view), .home (hit[1]),
        .trails_next (hit[2]), .view, .r00, .r01, .r10, .r11, .r12, .ou, .ov, .ok (mat_ok)
    );
    gx_render u_render (
        .clk, .rst_n, .rs, .r00, .r01, .r10, .r11, .r12, .ou, .ov, .arm (mat_ok), .busy (rbusy),
        .frames, .fb_we (fbw_we), .fb_addr (fbw_addr), .fb_d (fbw_d)
    );
    gx_fb u_fb (
        .clk, .a_addr (fba_addr), .a_we (fba_we), .a_d (fba_d), .a_q (fba_q),
        .b_addr (fbw_addr), .b_we (fbw_we), .b_d (fbw_d)
    );
    logic [3:0] dec;
    always_comb
        case (view.trails)
            2'd0: dec = 4'd15;
            2'd1: dec = 4'd4;
            2'd2: dec = 4'd2;
            default: dec = 4'd1;
        endcase
    gx_vga u_vga (
        .clk, .rst_n, .dec, .fb_addr (fba_addr), .fb_we (fba_we), .fb_d (fba_d), .fb_q (fba_q),
        .vblank, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs
    );
endmodule
