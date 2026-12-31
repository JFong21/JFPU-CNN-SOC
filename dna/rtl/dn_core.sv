// The DNA search engine without its network: everything on the engine clock (100 MHz on the
// board). dn_udp (on the Ethernet's 50 MHz) feeds it datagrams through a FIFO and takes its
// answers through another.
//
//   dn_cmd -> dn_ref (the reference), the pending query -> dn_engine (array, tracker, window
//   pass, traceback, renderer) -> dn_tx (results, acks, statistics) ; dn_vga shows it all.
module dn_core #(
    parameter int REF_AW     = 20,
    parameter int SEC_CYCLES = 100_000_000     // one second of the engine clock
)(
    input  logic        clk,
    input  logic        rst_n,
    // datagrams in: {first, last, byte}, the sender's IP and port first
    input  logic        r_valid,
    input  logic [9:0]  r_data,
    output logic        r_pop,
    // answers out: {last, byte}, the destination first; done_t toggles after each
    output logic        w_push,
    output logic [8:0]  w_data,
    input  logic        w_full,
    output logic        done_t,
    // counters from the network side (already in this clock)
    input  logic [31:0] ext_wait,
    input  logic [31:0] ext_stack,
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs,
    // for the LEDs and the 7-segment display
    output logic        busy,
    output logic [31:0] n_query,
    output logic [31:0] n_good,
    output logic [31:0] last_clocks,
    output logic [dn_pkg::SB-1:0] last_score
);
    import dn_pkg::*;
    // ---- requests ----------------------------------------------------------------------------------
    logic                rf_we, cov_clr, q_pend, q_take, ack_v, ack_done, st_v, st_done;
    logic [REF_AW-3:0]   rf_wa, rf_ra;
    logic [7:0]          rf_wd, rf_rd, q_m, ack_type;
    logic [REF_AW:0]     reflen;
    logic [6:0]          q_ra;
    logic [2:0]          q_rd, q_flags;
    score_t              q_sc;
    logic [3:0]          q_ma;
    logic [15:0]         q_id, q_port, ack_nb, a_port;
    logic [31:0]         q_rs, q_rlen, q_ip, ack_word, a_ip, n_dgram, n_bad, n_refb;
    // one register between the receive FIFO (an asynchronous LUT-RAM read) and the parser
    logic       c_valid, c_pop;
    logic [9:0] c_data;
    assign r_pop = r_valid && (!c_valid || c_pop);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin c_valid <= 1'b0; c_data <= '0; end
        else if (!c_valid || c_pop) begin c_valid <= r_valid; c_data <= r_data; end
    dn_cmd #(.REF_AW (REF_AW)) u_cmd (
        .clk, .rst_n, .r_valid (c_valid), .r_data (c_data), .r_pop (c_pop), .eng_busy (busy), .rf_we, .rf_wa, .rf_wd, .reflen, .cov_clr,
        .q_pend, .q_take, .q_ra, .q_rd, .q_m, .q_sc, .q_ma, .q_flags, .q_id, .q_rs, .q_rlen, .q_ip, .q_port,
        .ack_v, .ack_done, .ack_type, .ack_word, .ack_nb, .st_v, .st_done, .a_ip, .a_port,
        .n_dgram, .n_bad, .n_refb
    );
    dn_ref #(.REF_AW (REF_AW)) u_ref (.clk, .we (rf_we), .wa (rf_wa), .wd (rf_wd), .ra (rf_ra), .rd (rf_rd));

    // ---- the engine ----------------------------------------------------------------------------------
    logic                res_v, res_done, txt_we, cv_we, last_bin_v;
    logic [4:0]          res_flags;
    logic [15:0]         res_id, res_port, op_rd, cv_wd, cv_rd;
    logic [SB-1:0]       res_s1, res_s2;
    logic [31:0]         res_rs, res_re, res_clk, res_ip, n_clip, n_busy, n_res;
    logic [6:0]          res_qs, res_qe;
    logic [9:0]          res_n, res_nall, tx_ra, txt_wa;
    logic [7:0]          txt_wd;
    logic [8:0]          cv_a, last_bin;
    logic [4:0]          cov_sh;
    logic [47:0]         n_cells;
    dn_engine #(.REF_AW (REF_AW)) u_eng (
        .clk, .rst_n, .q_pend, .q_take, .q_ra, .q_rd, .q_m, .q_sc, .q_ma, .q_flags, .q_id, .q_rs, .q_rlen,
        .q_ip, .q_port, .reflen, .rf_ra, .rf_rd,
        .res_v, .res_done, .res_flags, .res_id, .res_s1, .res_s2, .res_rs, .res_re, .res_qs, .res_qe, .res_clk,
        .res_n, .res_nall, .res_ip, .res_port, .tx_ra, .op_rd,
        .txt_we, .txt_wa, .txt_wd, .cov_clr, .cv_a, .cv_we, .cv_wd, .cv_rd, .last_bin, .last_bin_v, .cov_sh,
        .n_query, .n_good, .n_clip, .n_cells, .n_busy, .busy
    );

    // ---- answers ----------------------------------------------------------------------------------------
    logic [31:0] stv [16];
    assign stv = '{n_dgram, n_bad, n_refb, 32'(reflen), n_query, n_res, n_good, n_cells[31:0], {16'd0, n_cells[47:32]},
                   n_busy, last_clocks, n_clip, ext_wait, ext_stack, {16'(NPE), 16'(WIN)}, 32'(1) << REF_AW};
    dn_tx u_tx (
        .clk, .rst_n, .w_push, .w_data, .w_full, .done_t,
        .res_v, .res_done, .res_flags, .res_id, .res_s1, .res_s2, .res_rs, .res_re, .res_qs, .res_qe, .res_clk,
        .res_n, .res_nall, .res_ip, .res_port, .tx_ra, .op_rd,
        .ack_v, .ack_done, .ack_type, .ack_word, .ack_nb, .st_v, .st_done, .a_ip, .a_port, .stv, .n_res
    );

    // ---- what the screen shows: the last result (taken as it is handed to dn_tx), cells a second ----------
    logic          res_q, have_res, sh_rev, sh_found, sh_clip;
    logic [15:0]   sh_id;
    logic [SB-1:0] sh_s2;
    logic [31:0]   sh_rs, sh_re;
    logic [6:0]    sh_qs, sh_qe;
    logic [47:0]   cps, cells_q;
    logic [$clog2(SEC_CYCLES + 1)-1:0] sec;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            res_q <= 1'b0; have_res <= 1'b0; sh_rev <= 1'b0; sh_found <= 1'b0; sh_clip <= 1'b0; sh_id <= '0;
            last_score <= '0; sh_s2 <= '0; sh_rs <= '0; sh_re <= '0; sh_qs <= '0; sh_qe <= '0; last_clocks <= '0;
            cps <= '0; cells_q <= '0; sec <= '0;
        end else begin
            res_q <= res_v;
            if (res_v && !res_q) begin
                have_res <= 1'b1; sh_rev <= res_flags[1]; sh_found <= res_flags[0]; sh_clip <= res_flags[2];
                sh_id <= res_id; last_score <= res_s1; sh_s2 <= res_s2; sh_rs <= res_rs; sh_re <= res_re;
                sh_qs <= res_qs; sh_qe <= res_qe; last_clocks <= res_clk;
            end
            if (sec == ($bits(sec))'(SEC_CYCLES - 1)) begin
                sec <= '0; cps <= n_cells - cells_q; cells_q <= n_cells;
            end else sec <= sec + 1'b1;
        end
    end
    logic [47:0] val [14];
    assign val = '{48'(reflen), 48'(n_query), 48'(n_good), 48'(last_clocks), n_cells, cps, 48'(sh_id),
                   48'(last_score), 48'(sh_s2), 48'(sh_rs) + 48'd1, 48'(sh_re) + 48'd1, 48'(sh_qs) + 48'd1,
                   48'(sh_qe) + 48'd1, 48'd512 << cov_sh};
    dn_vga u_vga (
        .clk, .rst_n, .txt_we, .txt_wa, .txt_wd, .cv_a, .cv_we, .cv_wd, .cv_rd, .last_bin, .last_bin_v,
        .val, .rev (sh_rev), .nohit (have_res && !sh_found), .clipped (sh_clip),
        .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs
    );
endmodule
