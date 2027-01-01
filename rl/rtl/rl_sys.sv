// The self-teaching game player without its pins: the learner (rl_core), the game on the screen
// (the demo game, played by the network or by you), training speed, the learning curve memory,
// the counters for the text panel, the screen (rl_vga) and a line over the UART per curve point:
//   "P ssss tttttttt ee rr\r\n"   (hex: seed, decisions, exam %, training %)
module rl_sys import rl_pkg::*; #(
    parameter int SEC_CYCLES = 50_000_000,        // clocks a second
    parameter int BAUD_DIV   = 50,                // 1 Mbaud at 50 MHz
    parameter int CE_DIV     = 2,                 // clocks a VGA pixel (25 MHz)
    parameter logic [2:0] SPEED0 = 3'd3           // training speed after power-up (64 a frame)
)(
    input  logic        clk,
    input  logic        rst_n,
    // keys (rl_keys)
    input  logic        k_left, k_right, k_hand, k_new, k_same, k_pause, k_view, k_speed,
    input  logic [2:0]  k_speed_v,
    // screen
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs,
    output logic        txd,
    // status for LEDs / 7-segment
    output logic [15:0] seed,
    output logic [6:0]  exam,
    output logic        human,
    output logic        learning,
    output logic        frame
);
    // ---- the learner -----------------------------------------------------------------------
    logic        restart_req, run_ok, dec_pulse, demo_req, demo_ack, pt_v, ready, busy;
    logic [15:0] seed_in, eps;
    logic [1:0]  demo_a;
    logic signed [15:0] demo_q [3];
    st_t         train_st, dg_st;
    logic [6:0]  pt_exam, pt_train;
    logic [31:0] t;
    logic [2:0]  lr;
    rl_core u_core (.clk, .rst_n, .restart (restart_req), .seed_in, .run_ok, .dec_pulse, .demo_req,
                    .demo_st (dg_st), .demo_ack, .demo_a, .demo_q, .train_st, .pt_v, .pt_exam, .pt_train,
                    .t, .seed, .eps, .lr, .ready, .busy);
    logic ready_q;
    wire  restarted = ready_q && !ready;            // the core began learning again
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            restart_req <= 1'b0; seed_in <= 16'd1; ready_q <= 1'b0;
        end else begin
            ready_q <= ready;
            if (k_new || k_same) begin
                restart_req <= 1'b1; seed_in <= k_new ? seed + 16'd1 : seed;
            end else if (!ready) restart_req <= 1'b0;
        end
    end

    // ---- training speed: decisions a frame -----------------------------------------------------
    logic [2:0]  speed;
    logic        paused, view;
    logic [9:0]  nframe;                        // decisions this frame
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            speed <= SPEED0; paused <= 1'b0; view <= 1'b0; nframe <= '0;
        end else begin
            if (k_speed) begin speed <= k_speed_v; paused <= 1'b0; end
            if (k_pause) paused <= !paused;
            if (k_view)  view <= !view;
            if (frame)          nframe <= '0;
            else if (dec_pulse) nframe <= nframe + 10'd1;
        end
    end
    logic [9:0] limit;
    always_comb case (speed)
        3'd1:    limit = 10'd1;
        3'd2:    limit = 10'd8;
        3'd3:    limit = 10'd64;
        default: limit = 10'd512;
    endcase
    assign learning = ready && !paused && speed != 3'd0;
    assign run_ok = learning && (speed >= 3'd5 || nframe < limit);

    // ---- the game on the screen ----------------------------------------------------------------
    logic        dg_load, dg_step;
    logic [1:0]  dg_a, ai_a;
    logic signed [1:0] dg_rew;
    logic        dg_done, stepped;
    logic [1:0]  fcnt;
    logic signed [15:0] q_show [3];
    rl_game u_dg (.clk, .rst_n, .load (dg_load), .seed (32'hD3E0), .step (dg_step), .a (dg_a),
                  .st (dg_st), .rew (dg_rew), .done (dg_done));
    assign dg_a = human ? (k_left && !k_right ? 2'd0 : k_right && !k_left ? 2'd2 : 2'd1) : ai_a;
    logic [15:0] ai_hit, ai_miss, you_hit, you_miss;      // BCD, 4 digits
    function automatic logic [15:0] bcd_inc(input logic [15:0] b);
        logic [15:0] r;
        logic        c;
        if (b == 16'h9999) return b;
        r = b; c = 1'b1;
        for (int i = 0; i < 4; i++) begin
            if (c) begin
                if (r[4 * i +: 4] == 4'd9) r[4 * i +: 4] = 4'd0;
                else begin r[4 * i +: 4] = r[4 * i +: 4] + 4'd1; c = 1'b0; end
            end
        end
        return r;
    endfunction
    logic rst_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dg_load <= 1'b0; dg_step <= 1'b0; ai_a <= 2'd1; human <= 1'b0; fcnt <= '0; demo_req <= 1'b0;
            stepped <= 1'b0; ai_hit <= '0; ai_miss <= '0; you_hit <= '0; you_miss <= '0; rst_q <= 1'b0;
            for (int a = 0; a < 3; a++) q_show[a] <= '0;
        end else begin
            rst_q <= 1'b1;
            dg_load <= !rst_q;
            dg_step <= 1'b0;
            stepped <= dg_step;
            if (k_left || k_right) human <= 1'b1;
            if (k_hand) human <= 1'b0;
            if (frame) begin
                dg_step <= 1'b1;
            end
            // after each step: count; every SKIP frames ask the network for its move
            if (stepped) begin
                if (dg_rew == 2'sd1)  begin if (human) you_hit <= bcd_inc(you_hit);  else ai_hit <= bcd_inc(ai_hit);  end
                if (dg_rew == -2'sd1) begin if (human) you_miss <= bcd_inc(you_miss); else ai_miss <= bcd_inc(ai_miss); end
                fcnt <= fcnt + 2'd1;
                if (fcnt == 2'(SKIP - 1) && ready) demo_req <= 1'b1;
            end
            if (demo_ack) begin
                demo_req <= 1'b0; ai_a <= demo_a;
                for (int a = 0; a < 3; a++) q_show[a] <= demo_q[a];
            end
            if (restarted) begin
                demo_req <= 1'b0; ai_hit <= '0; ai_miss <= '0; you_hit <= '0; you_miss <= '0;
            end
        end
    end

    // ---- the learning curve --------------------------------------------------------------------
    logic [7:0]  wp, cv_addr;
    logic [8:0]  npts;
    logic [13:0] cv_rd;
    logic [6:0]  best, train;
    (* ram_style = "block" *) logic [13:0] curve [256];
    always_ff @(posedge clk) begin
        if (pt_v) curve[wp] <= {pt_train, pt_exam};
        cv_rd <= curve[cv_addr];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= '0; npts <= '0; exam <= '0; best <= '0; train <= '0;
        end else if (restarted) begin
            wp <= '0; npts <= '0; exam <= '0; best <= '0; train <= '0;
        end else if (pt_v) begin
            wp <= wp + 8'd1;
            if (npts != 9'd256) npts <= npts + 9'd1;
            exam <= pt_exam; train <= pt_train;
            if (pt_exam > best) best <= pt_exam;
        end
    end

    // ---- decisions (BCD) and decisions a second -----------------------------------------------------
    logic [31:0] dec_bcd;
    logic [27:0] rate_bcd, rate_cnt;
    logic [26:0] sec;
    function automatic logic [31:0] bcd8_inc(input logic [31:0] b);
        logic [31:0] r;
        logic        c;
        if (b == 32'h99999999) return b;
        r = b; c = 1'b1;
        for (int i = 0; i < 8; i++) begin
            if (c) begin
                if (r[4 * i +: 4] == 4'd9) r[4 * i +: 4] = 4'd0;
                else begin r[4 * i +: 4] = r[4 * i +: 4] + 4'd1; c = 1'b0; end
            end
        end
        return r;
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dec_bcd <= '0; rate_bcd <= '0; rate_cnt <= '0; sec <= '0;
        end else begin
            if (restarted)      dec_bcd <= '0;
            else if (dec_pulse) dec_bcd <= bcd8_inc(dec_bcd);
            if (sec == 27'(SEC_CYCLES - 1)) begin
                sec <= '0; rate_bcd <= rate_cnt; rate_cnt <= dec_pulse ? 28'd1 : 28'd0;
            end else begin
                sec <= sec + 27'd1;
                if (dec_pulse) rate_cnt <= 28'(bcd8_inc({4'd0, rate_cnt}));
            end
        end
    end

    // ---- the screen -----------------------------------------------------------------------------
    logic [6:0] epsp;                             // epsilon in percent (registered: a multiply)
    always_ff @(posedge clk) epsp <= 7'((32'(eps) * 32'd100) >> 16);
    rl_vga #(.CE_DIV (CE_DIV)) u_vga (.clk, .rst_n, .show_st (view ? train_st : dg_st), .human, .q (q_show), .cv_addr, .cv_rd,
                  .npts, .wp, .seed, .dec_bcd, .rate_bcd, .exam, .best, .train,
                  .epsp (epsp), .lr,
                  .w_speed ({1'b0, speed}), .w_state (!ready ? 4'd9 : learning ? 4'd10 : 4'd11),
                  .w_screen (view ? 4'd8 : human ? 4'd7 : 4'd6),
                  .ai_hit_bcd (ai_hit), .ai_miss_bcd (ai_miss), .you_hit_bcd (you_hit), .you_miss_bcd (you_miss),
                  .frame, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);

    // ---- a UART line per curve point ----------------------------------------------------------------
    logic        tx_v, tx_busy;
    logic [7:0]  tx_d;
    logic [4:0]  ci;                            // character being sent, 0..22; 23 = idle
    logic [15:0] l_seed;
    logic [31:0] l_t;
    logic [6:0]  l_e, l_r;
    logic        rx_v_unused;
    logic [7:0]  rx_d_unused;
    ch_uart #(.DIV (BAUD_DIV)) u_uart (.clk, .rst_n, .rxd (1'b1), .rx_v (rx_v_unused), .rx_d (rx_d_unused),
                                       .tx_v, .tx_d, .tx_busy, .txd);
    function automatic logic [7:0] hexa(input logic [3:0] v);
        return (v < 4'd10) ? 8'h30 + 8'(v) : 8'h37 + 8'(v);
    endfunction
    logic [7:0] ch;
    always_comb begin
        case (ci)
            5'd0:  ch = "P";
            5'd1, 5'd6, 5'd15, 5'd18: ch = " ";
            5'd2, 5'd3, 5'd4, 5'd5: ch = hexa(l_seed[4 * (5 - ci) +: 4]);
            5'd7, 5'd8, 5'd9, 5'd10, 5'd11, 5'd12, 5'd13, 5'd14: ch = hexa(l_t[4 * (14 - ci) +: 4]);
            5'd16: ch = hexa({1'b0, l_e[6:4]});
            5'd17: ch = hexa(l_e[3:0]);
            5'd19: ch = hexa({1'b0, l_r[6:4]});
            5'd20: ch = hexa(l_r[3:0]);
            5'd21: ch = 8'h0D;
            default: ch = 8'h0A;
        endcase
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ci <= 5'd23; tx_v <= 1'b0; tx_d <= '0; l_seed <= '0; l_t <= '0; l_e <= '0; l_r <= '0;
        end else begin
            tx_v <= 1'b0;
            if (pt_v && ci == 5'd23) begin
                ci <= '0; l_seed <= seed; l_t <= t; l_e <= pt_exam; l_r <= pt_train;
            end else if (ci != 5'd23 && !tx_busy && !tx_v) begin
                tx_v <= 1'b1; tx_d <= ch; ci <= ci + 5'd1;
            end
        end
    end
endmodule
