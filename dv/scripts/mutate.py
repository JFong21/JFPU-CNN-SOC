#!/usr/bin/env python3
"""Mutation check: inject known bugs into the RTL, one at a time, and make sure the
testbench catches every one of them.

    mutate.py [--only NAME[,NAME...]] [--list] [--keep]

Each mutant is a one-line edit of one RTL file plus the dv/Makefile targets that are
expected to kill it. The work happens in a private copy of the repo (build/mutate/
under dv/), so the working tree is never touched. A mutant "survives" if every one of
its targets still passes; the script exits non-zero if any survive.

The list mixes bugs the existing tests were already strong on with the classes this
testbench was written for: off-by-one size checks, status timing, CSR locking, abort
cleanup, decode windows, FIFO edges, debounce timing.
"""
import argparse
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))

# name, file, old text, new text, targets
MUTANTS = [
    # ---- weights in DDR2 (rtl/accel/wcache.sv, rtl/ddr/) ----
    ('wc_rb_overtakes_line', 'rtl/accel/wcache.sv',      # the bug test_writes found
     'assign issue_rb = !pw_v && !ln_v && rb_pend && credit;',
     'assign issue_rb = !pw_v && rb_pend && credit;', ['wcache']),
    ('wc_short_write_queue', 'rtl/accel/wcache.sv',     # the cause of a random accel_ddr failure
     'parameter int WQ      = 16,', 'parameter int WQ      = 2,', ['wcache']),
    ('wc_grant_before_arrival', 'rtl/accel/wcache.sv',
     'assign has  = act && b >= lo && e <= fptr;', 'assign has  = act && b >= lo && e <= iptr;', ['wcache']),
    ('wc_stale_fill_kept', 'rtl/accel/wcache.sv',
     'assign kill_f  = bw_en || miss;', "assign kill_f  = 1'b0;", ['wcache']),
    ('wc_stale_rb_kept', 'rtl/accel/wcache.sv',
     'assign kill_rb = rb_start;', "assign kill_rb = 1'b0;", ['wcache']),
    ('ddr_no_wait_for_reads', 'rtl/ddr/ddr_bridge.sv',
     "else if (u_out == '0) u_rst_n <= 1'b1;", "else u_rst_n <= 1'b1;", ['wcache']),
    ('ddr_half_write', 'rtl/ddr/ddr_bridge.sv',
     'assign app_wdf_wren = go && q_we && wr_ok;', 'assign app_wdf_wren = go && q_we && app_wdf_rdy;', ['wcache']),
    ('fifo_full_late', 'rtl/ddr/async_fifo.sv',
     'assign w_full = wg == {~rg_w2[AW:AW-1], rg_w2[AW-2:0]};',
     'assign w_full = wg == {rg_w2[AW], ~rg_w2[AW-1], rg_w2[AW-2:0]};', ['wcache']),
    # (wt_tile <= wgnt_addr can't be mutated usefully: the ring address of a block is its base
    # mod DEPTH, which the engine's own tile pointer also holds)
    ('eng_no_wait_for_weights', 'rtl/accel/accel_engine.sv',
     'assign wwait     = WCACHE && st == BIAS && bcnt == (FB+1)\'(COLS) && !wgnt;',
     'assign wwait     = 1\'b0;', ['accel_ddr']),
    ('uart_no_overrun', 'rtl/uart.sv',
     "if (rx_full) overrun <= 1'b1;", "if (1'b0) overrun <= 1'b1;", ['uart']),
    ('uart_pop_empty', 'rtl/uart.sv',
     "assign pop_rx  = stb && !we && off == 2'd0 && !rx_empty;",
     "assign pop_rx  = stb && !we && off == 2'd0;", ['uart']),
    ('uart_txfull_bit', 'rtl/uart.sv',
     "{28'd0, tx_empty && !tx_busy, overrun, tx_full, !rx_empty}",
     "{28'd0, tx_empty && !tx_busy, overrun, tx_empty, !rx_empty}", ['uart']),
    ('uart_stop_ignored', 'rtl/uart.sv',
     "if (rx_s2) begin\n                        rx_push <= 1'b1;",
     "if (1'b1) begin\n                        rx_push <= 1'b1;", ['uart']),
    ('uart_clear_any_lane', 'rtl/uart.sv',
     "if (stb && we && off == 2'd1 && sel[0] && dat_w[2]) overrun <= 1'b0;",
     "if (stb && we && off == 2'd1 && dat_w[2]) overrun <= 1'b0;", ['uart']),
    ('gpio_blank_lane', 'rtl/gpio.sv',
     "5'h03: if (sel[0]) blank_r <= dat_w[7:0];", "5'h03: if (sel[1]) blank_r <= dat_w[7:0];",
     ['gpio']),
    ('gpio_debounce_short', 'rtl/gpio.sv',
     "end else if (db_cnt[i] == DBW'(DEBOUNCE_CYCLES)) begin",
     "end else if (db_cnt[i] == DBW'(DEBOUNCE_CYCLES - 1)) begin", ['gpio']),
    ('gpio_sticky_any_lane', 'rtl/gpio.sv',
     "if (wr && off == 5'h05 && sel[1])", "if (wr && off == 5'h05)", ['gpio']),
    ('gpio_digit_order', 'rtl/gpio.sv',
     "an_n  <= blank_r[digit] ? 8'hFF : ~(8'd1 << digit);",
     "an_n  <= blank_r[digit] ? 8'hFF : ~(8'd1 << (digit ^ 3'd1));", ['gpio']),
    # the detector build (BIG): the bus-level registered read path (a read acked on the second
    # cycle), its map, the board tops
    # (the four "a_grp_q / wbuf_lane_q latched on every cycle" mutants are gone: since the read
    # is acked on the second cycle, the select is used in the cycle right after the strobe,
    # before anything else could be latched, so they became equivalent)
    ('big_act_rd_ack_early', 'rtl/accel/act_buf.sv',
     'ack     <= (stb && (we || !A_REG)) || rd_q;', 'ack     <= stb;', ['fabric_big']),
    ('big_wbuf_rd_ack_early', 'rtl/accel/accel_top.sv',
     'wbuf_ack  <= (wbuf_stb && (we || !BUS_REG)) || wbuf_rd_q;', 'wbuf_ack  <= wbuf_stb;', ['fabric_big']),
    ('big_bias_wr_ack_late', 'rtl/accel/accel_top.sv',
     'bias_ack  <= (bias_stb && (we || !BUS_REG)) || bias_rd_q;', 'bias_ack  <= (bias_stb && !BUS_REG) || bias_rd_q;', ['fabric_big']),
    ('eth_ram_rd_ack_early', 'rtl/video_eth.sv',
     'ack      <= (stb && !ram_rd) || ram_rd_q;', 'ack      <= stb;', ['video_eth']),
    ('eth_ram_data_sel', 'rtl/video_eth.sv',
     'assign dat_r = ram_ack ? ram_r : reg_q;', 'assign dat_r = ram_rd_q ? ram_r : reg_q;', ['video_eth']),
    ('big_act_window', 'rtl/soc_pkg.sv',
     "'{12, 12, 16, 16, 19, 20, 11, 8, 8, 12}", "'{12, 12, 15, 16, 19, 20, 11, 8, 8, 12}", ['bus_big', 'fabric_big']),
    ('big_video_window', 'rtl/soc_pkg.sv',
     "'{12, 12, 16, 16, 19, 20, 11, 8, 8, 12}", "'{12, 12, 16, 16, 19, 19, 11, 8, 8, 12}", ['bus_big', 'fabric_big']),
    ('board_rst_short', 'board/nexys_a7_top.sv',
     "assign rst_n = rst_sr[3];", "assign rst_n = rst_sr[2];", ['board_base']),
    ('board_rst_sync_assert', 'board/nexys_a7_top.sv',
     "always_ff @(posedge clk or negedge CPU_RESETN or negedge locked) begin",
     "always_ff @(posedge clk or negedge locked) begin", ['board_base']),
    ('board_lock_ignored', 'board/nexys_a7_top.sv',
     "if (!CPU_RESETN || !locked) rst_sr <= '0;", "if (!CPU_RESETN) rst_sr <= '0;", ['board_mmcm']),
    ('board_det_lock_ignored', 'board/nexys_a7_det_top.sv',
     "if (!CPU_RESETN || !locked) rst_sr <= '0;", "if (!CPU_RESETN) rst_sr <= '0;", ['board_det']),
    ('board_det_mdio_dir', 'board/nexys_a7_det_top.sv',
     "IOBUF u_mdio (.I (mdio_o), .T (!mdio_oe),", "IOBUF u_mdio (.I (mdio_o), .T (mdio_oe),", ['board_det']),
    ('bus_bias_window', 'rtl/soc_pkg.sv',
     "'{12, 12, 13, 13, 13, 17, 8, 8, 8, 8}", "'{12, 12, 13, 13, 13, 17, 9, 8, 8, 8}", ['bus', 'fabric']),
    ('bus_slot_decode', 'rtl/soc_bus.sv',
     "hit[i] = (m_adr[27:24] == 4'(i))", "hit[i] = (m_adr[26:24] == 3'(i))", ['bus', 'fabric']),
    ('bus_default_data', 'rtl/soc_bus.sv',
     "m_dat_r = {32{def_ack}} & DEFAULT_RDATA;", "m_dat_r = {32{def_ack}} & 32'hDEAD_BEEE;",
     ['bus', 'fabric']),
    ('rom_last_word', 'rtl/image_rom.sv',
     "in_range <= idx < 15'(WORDS);", "in_range <= idx < 15'(WORDS - 1);", ['rom']),
    ('fabric_rom_on_bias', 'rtl/soc_fabric.sv',
     ".stb   (s_stb[S_ROM]),", ".stb   (s_stb[S_ROM] | s_stb[S_BIAS]),", ['fabric']),
    ('accel_vrows', 'rtl/accel/accel_engine.sv',
     "vrows    <= min8(9'(wo) - 9'(x0) - 9'd8);", "vrows    <= min8(9'(wo) - 9'(x0) - 9'd7);",
     ['accel']),
    ('accel_b_end_check', 'rtl/accel/accel_engine.sv',
     "|| w_end > 23'(WB_DEPTH) || b_end > 10'(1 << B_AW)", "|| w_end > 23'(WB_DEPTH) || b_end > 10'(1 << B_AW) + 10'd1", ['accel', 'accel_big']),
    ('accel_w_end_check', 'rtl/accel/accel_engine.sv',
     "|| w_end > 23'(WB_DEPTH) || b_end", "|| w_end > 23'(WB_DEPTH) + 23'd1 || b_end", ['accel', 'accel_big']),
    ('accel_out_check', 'rtl/accel/accel_engine.sv',
     "out_bytes > 24'(1 << ACT_AW)", "out_bytes >= 24'(1 << ACT_AW)", ['accel']),     # 8193 B is not a reachable size
    ('accel_raw_cout', 'rtl/accel/accel_engine.sv',
     "cfg_cout > 8'd16", "cfg_cout > 8'd17", ['accel']),
    ('accel_flush_short', 'rtl/accel/accel_engine.sv',
     "if (wcnt == 6'(RQ_LAT + 1)) begin", "if (wcnt == 6'(RQ_LAT - 2)) begin", ['accel']),
    ('accel_abort_drain', 'rtl/accel/accel_engine.sv',
     "end else if (abort) begin\n            for (int t = 0; t < RQ_LAT; t++) sb_we[t] <= 1'b0;",
     "end else if (1'b0) begin\n            for (int t = 0; t < RQ_LAT; t++) sb_we[t] <= 1'b0;",
     ['accel']),
    ('accel_start_lock', 'rtl/accel/accel_top.sv',
     "start    <= csr_wr && off == 6'h00 && dat_w[0] && !dat_w[1] && !locked;",
     "start    <= csr_wr && off == 6'h00 && dat_w[0] && !dat_w[1] && !busy;", ['accel']),
    ('accel_cfg_lock', 'rtl/accel/accel_top.sv',
     "if (csr_wr && !locked) begin", "if (csr_wr && !busy) begin", ['accel']),
    ('accel_status_gap', 'rtl/accel/accel_top.sv',
     "(done_st || eng_done) && !start", "done_st && !start", ['accel']),
    ('accel_wbuf_lane', 'rtl/accel/accel_top.sv',
     "wbuf_a_q[32*wbuf_lane_q +: 32]", "wbuf_a_q[32*(wbuf_lane_q ^ 1'b1) +: 32]", ['accel', 'fabric']),
    ('accel_soft_rst_err', 'rtl/accel/accel_top.sv',
     "            if (soft_rst) begin\n                done_st <= 1'b0;\n                err_st  <= 1'b0;",
     "            if (soft_rst) begin\n                done_st <= 1'b0;", ['accel']),
    ('act_buf_row_wrap', 'rtl/accel/act_buf.sv',
     "assign row = b_row0 + ((LB'(k) < b_off) ? RW'(1) : RW'(0));",
     "assign row = b_row0 + ((LB'(k) <= b_off) ? RW'(1) : RW'(0));", ['act_buf', 'accel']),
    ('requant_round', 'rtl/accel/requant.sv',
     "assign q3p1 = q3[8:0] + 9'd1;", "assign q3p1 = q3[8:0] + 9'd0;", ['requant']),
    ('requant_relu', 'rtl/accel/requant.sv',
     "else if (relu && q3 <= -49'sd2)", "else if (relu && q3 <= -49'sd4)", ['requant']),
    # the detector build (BIG): stride, padding, read/write latency, banking, the bus read path
    ('big_stride_lane', 'rtl/accel/accel_engine.sv',
     'act_rd_data[8*(cfg_s2 ? 2*i : i) +: 8]', 'act_rd_data[8*i +: 8]', ['accel_big_pipe']),
    ('big_stride_tile_step', 'rtl/accel/accel_engine.sv',
     "in_tile  <= in_tile + (cfg_s2 ? 16'd16 : 16'd8);", "in_tile  <= in_tile + 16'd8;", ['accel_big_pipe']),
    ('big_stride_row_step', 'rtl/accel/accel_engine.sv',
     "w_step <= cfg_s2 ? {cfg_w, 1'b0} : {1'b0, cfg_w};", "w_step <= {1'b0, cfg_w};", ['accel_big', 'accel_big_pipe']),
    ('big_pad_top_row', 'rtl/accel/accel_engine.sv',
     " in_row   <= cfg_pad ? -16'(cfg_w)        : '0;", " in_row   <= '0;", ['accel_big_pipe']),
    ('big_pad_mask_bottom', 'rtl/accel/accel_engine.sv',
     "assign row_ok = yy >= 0 && yy < $signed({3'b000, cfg_h});", 'assign row_ok = yy >= 0;', ['accel_big_pipe']),
    ('big_pad_mask_right', 'rtl/accel/accel_engine.sv',
     "xx < $signed({4'b0000, cfg_w});", "xx <= $signed({4'b0000, cfg_w});", ['accel_big_pipe']),
    ('big_pad_out_h', 'rtl/accel/accel_engine.sv',
     "ho   <= 8'(((9'(cfg_h) + (cfg_pad ? 9'd2 : 9'd0)", "ho   <= 8'(((9'(cfg_h) + (cfg_pad ? 9'd1 : 9'd0)", ['accel_big']),
    ('big_pad_check_kw', 'rtl/accel/accel_engine.sv',
     "(cfg_pad && (cfg_kh != 4'd3 || cfg_kw != 4'd3))", "(cfg_pad && cfg_kh != 4'd3)", ['accel_big']),
    # the detector's pipelined schedule (PIPE=1, pe_array_pipe)
    ('big_pipe_no_pad', 'rtl/accel/accel_engine.sv',
     "else if (p_len != k_len) st <= PAD;", "else if (1'b0)           st <= PAD;", ['accel_big_pipe']),
    ('big_pipe_prev_vrows', 'rtl/accel/accel_engine.sv',
     "prev_vrows <= ZSKIP ? zc_vrows : vrows;", "prev_vrows <= ZSKIP ? zc_vrows : 4'd8;", ['accel_big_pipe']),
    ('big_pipe_flush_early', 'rtl/accel/accel_engine.sv',
     "wcnt <= (dl_any || dr_active) ? 6'd0 : wcnt + 6'd1;", "wcnt <= wcnt + 6'd1;", ['accel_big']),
    ('big_pipe_bias_late', 'rtl/accel/pe_array_pipe.sv',
     "acc         <= (f_d ? bias[j] : acc) + 32'(prod);", "acc         <= (f_d ? 32'd0 : acc) + 32'(prod);", ['accel_big']),
    ('big_rd_latency', 'rtl/accel/accel_engine.sv',
     'localparam int RD_LAT    = BIG ? 4 : 2;', 'localparam int RD_LAT    = BIG ? 5 : 2;', ['accel_big']),
    ('big_mask_pipe', 'rtl/accel/accel_engine.sv',
     'ok_q[2]     <= ok_q[1];', 'ok_q[2]     <= ok_q[0];', ['accel_big_pipe']),
    # zero skipping (ZSKIP, MODE[5]; guide 30): accel_big checks outputs and RUN_CYCLES
    ('zs_no_vrows_mask', 'rtl/accel/accel_engine.sv',    # the bug the cycle model found
     "cfg_w}) && 4'(i) < p_vrows;", "cfg_w});", ['accel_big']),
    ('zs_no_pmin_wait', 'rtl/accel/accel_engine.sv',
     "assign may  = !have_prev || pcnt >= 7'(P_MIN);", "assign may  = 1'b1;", ['accel_big']),
    ('zs_drop_zero_first', 'rtl/accel/accel_engine.sv',
     "assign z_push = s4v && (s4m.last_end || s4m.first || s4nz != 3'd0);",
     "assign z_push = s4v && (s4m.last_end || s4nz != 3'd0);", ['accel_big']),
    ('zs_s2_lane', 'rtl/accel/accel_engine.sv',
     "act_rd_data[8*(cfg_s2 ? j + 2*i : j + i) +: 8]", "act_rd_data[8*(j + i) +: 8]", ['accel_big']),
    ('zs_s2_step', 'rtl/accel/accel_engine.sv',
     "assign step     = cfg_s2 ? 4'd2 : 4'd3;", "assign step     = 4'd3;", ['accel_big']),
    ('zs_lane_delay', 'rtl/accel/accel_engine.sv',
     "assign zs_lane_act = ld[2];", "assign zs_lane_act = ld[1];", ['accel_big']),
    ('zs_kb_kept', 'rtl/accel/accel_engine.sv',
     "p_c <= '0; p_c_off <= '0; p_kb <= '0;", "p_c <= '0; p_c_off <= '0;", ['accel_big']),
    ('zs_off_still_skips', 'rtl/accel/accel_engine.sv',
     "(!cfg_zs || cut[j] != 64'd0)", "(cut[j] != 64'd0)", ['accel_big']),
    ('zs_fifo_overfill', 'rtl/accel/accel_engine.sv',
     "assign issue    = p_run && z_used < 5'(ZD);", "assign issue    = p_run && z_used <= 5'(ZD);", ['accel_big']),
    # (the order of a slot's cycles doesn't matter: integer sums commute, so picking the last
    # non-zero k first is an equivalent mutant, not a bug)
    ('zs_pop_early', 'rtl/accel/accel_engine.sv',
     "assign rest = rem & ~pick;", "assign rest = 3'd0;", ['accel_big']),
    ('big_wr_latency', 'rtl/accel/accel_engine.sv',
     'localparam int RQ_LAT    = RQ_REQ + (BIG ? 1 : 0);', 'localparam int RQ_LAT    = RQ_REQ;', ['accel_big']),
    ('big_bank_offset_reg', 'rtl/accel/act_buf.sv',
     'off_r  <= b_off_q;', 'off_r  <= b_off;', ['accel_big']),
    ('eth_fcs_not_inverted', 'rtl/video_eth.sv',
     'txd_o <= ~crc[2*(4*n[1:0] + d) +: 2];', 'txd_o <= crc[2*(4*n[1:0] + d) +: 2];', ['video_eth']),
    ('eth_tx_no_padding', 'rtl/video_eth.sv',
     "assign total = (len < 11'd60) ? 11'd60 : len;", 'assign total = len;', ['video_eth']),
    ('eth_fcs_unchecked', 'rtl/video_eth.sv',
     "if (crc == 32'hDEBB20E3) begin", "if (1'b1) begin", ['video_eth']),
    ('eth_sfd', 'rtl/video_eth.sv',
     "else if (rxd_i == 2'b11) begin", 'else if (rxd_i[1]) begin', ['video_eth']),
    ('eth_dv_one_low_ends', 'rtl/video_eth.sv',
     'if (!dv_i && !dv_q) begin', 'if (!dv_i) begin', ['video_eth']),
    ('eth_padding_as_pixels', 'rtl/video_eth.sv',
     "assign pix = pay && {1'b0, pidx} + 17'd16 < {1'b0, ulen} && off", "assign pix = pay && off", ['video_eth']),
    ('eth_offset_wraps', 'rtl/video_eth.sv',
     "if (off != 32'hFFFFFFFF) off <= off + 32'd1;", "off <= off + 32'd1;", ['video_eth']),
    ('eth_no_fcs_delay', 'rtl/video_eth.sv',
     "assign pay = byte_v && video && n >= 12'(HDR + 4);", "assign pay = byte_v && video && n >= 12'(HDR);",
     ['video_eth']),
    ('eth_same_id_not_closed', 'rtl/video_eth.sv',
     "have_id <= sum != (CW+1)'(FRAME_BYTES);", "have_id <= 1'b1;", ['video_eth']),
    ('eth_overshoot_wraps', 'rtl/video_eth.sv',
     "cnt     <= sum > (CW+1)'(FRAME_BYTES) ? CW'(FRAME_BYTES + 1) : CW'(sum);", "cnt     <= CW'(sum);",
     ['video_eth']),
    ('eth_short_ulen_restarts', 'rtl/video_eth.sv',
     "if (video && n >= 12'(HDR + 4) && ulen >= 16'd16 &&", "if (video && n >= 12'(HDR + 4) && 1'b1 &&",
     ['video_eth']),
    ('eth_truncated_counts', 'rtl/video_eth.sv',
     "{1'b0, pidx} + 17'd16 >= {1'b0, ulen}) begin", "1'b1) begin", ['video_eth']),
    ('eth_ihl_unchecked', 'rtl/video_eth.sv',
     "if (n == 12'd14 && sh != 8'h45) video <= 1'b0;", '', ['video_eth']),
    ('eth_mf_unchecked', 'rtl/video_eth.sv',
     "if (n == 12'd20 && sh[5:0] != 6'd0) video <= 1'b0;", "if (n == 12'd20 && sh[4:0] != 5'd0) video <= 1'b0;",
     ['video_eth']),
    ('eth_frag_lo_unchecked', 'rtl/video_eth.sv',
     "if (n == 12'd21 && sh != 8'h00) video <= 1'b0;", '', ['video_eth']),
    ('eth_df_rejected', 'rtl/video_eth.sv',
     "if (n == 12'd20 && sh[5:0] != 6'd0) video <= 1'b0;", "if (n == 12'd20 && sh != 8'd0) video <= 1'b0;",
     ['video_eth']),
    ('eth_src_ip_shifted', 'rtl/video_eth.sv',
     "hdr[8*(n - 12'd18) +: 8] <= sh;", "hdr[8*(n - 12'd19) +: 8] <= sh;", ['video_eth']),
    ('eth_clear_beats_set', 'rtl/video_eth.sv',
     "if (other_tgl != other_tgl_q) begin rx_valid_st <= 1'b1;",
     "if (other_tgl != other_tgl_q && !(wr_regs && adr[7:2] == 6'h00 && dat_w[1])) begin rx_valid_st <= 1'b1;",
     ['video_eth']),
    ('eth_holes_alias_regs', 'rtl/video_eth.sv',
     "if (!sel_regs) reg_q <= 32'd0;", "if (1'b0) reg_q <= 32'd0;", ['video_eth']),
    ('eth_pidx_wraps', 'rtl/video_eth.sv',
     "if (pidx != 16'hFFFF) pidx <= pidx + 16'd1;", "pidx <= pidx + 16'd1;", ['video_eth']),
    ('eth_len_wraps', 'rtl/video_eth.sv',
     "if (n != 12'hFFF) n <= n + 12'd1;", "n <= n + 12'd1;", ['video_eth']),
    ('eth_hold_ignored', 'rtl/video_eth.sv',
     "&& !hold_q && n < 12'd2048) rx_we", "&& n < 12'd2048) rx_we", ['video_eth']),
    ('eth_port_lo_unchecked', 'rtl/video_eth.sv',
     "if (n == 12'd37 && sh != 8'h8D) video <= 1'b0;", '', ['video_eth']),
    ('eth_src_dst_port', 'rtl/video_eth.sv',
     "if (n >= 12'd34 && n < 12'd36) hdr[8*(n - 12'd28) +: 8] <= sh;",
     "if (n >= 12'd36 && n < 12'd38) hdr[8*(n - 12'd30) +: 8] <= sh;", ['video_eth']),
    ('eth_src_last_packet', 'rtl/video_eth.sv',
     "if (good_tgl != good_tgl_q) good_cnt <= good_cnt + 16'd1;",
     "if (good_tgl != good_tgl_q) begin good_cnt <= good_cnt + 16'd1; src_st <= u_rx_mac.hdr; end",
     ['video_eth']),
    # the smart camera: VGA overlay, camera input, and the shared frame RAM port
    ('vga_hsync_late', 'rtl/vga_overlay.sv',
     "hs_o  <= !(hc >= 10'(H_VIS + H_FP) && hc < 10'(H_VIS + H_FP + H_SY));",
     "hs_o  <= !(hc >= 10'(H_VIS + H_FP + 1) && hc < 10'(H_VIS + H_FP + H_SY + 1));", ['vga']),
    ('vga_border_3px', 'rtl/vga_overlay.sv',
     "edge_ = hc <= X0 + 10'd1 ||", "edge_ = hc <= X0 + 10'd2 ||", ['vga']),
    ('vga_priority_reversed', 'rtl/vga_overlay.sv',
     "for (int i = NR - 1; i >= 0; i--)", "for (int i = 0; i < NR; i++)", ['vga']),
    ('vga_commit_immediate', 'rtl/vga_overlay.sv',
     "end else if (blank_start && commit_req != commit_ack) begin", "end else if (commit_req != commit_ack) begin",
     ['vga']),
    ('vga_ignores_grant', 'rtl/vga_overlay.sv',
     "pend <= busy && rd_gnt;", "pend <= busy;", ['vga']),
    ('vga_fetch_wrong_row', 'rtl/vga_overlay.sv',
     "assign start_row = vc == 10'(V_TOT - 1) ? 7'd0 : 7'(vc[9:2]) + 7'd1;",
     "assign start_row = vc == 10'(V_TOT - 1) ? 7'd0 : 7'(vc[9:2]);", ['vga']),
    ('cam_no_decim_skip', 'rtl/cam_dvp.sv',
     "(decim ? (!sx[0] && !sy[0] &&", "(decim ? (!sx[0] &&", ['cam']),
    ('cam_green_bits', 'rtl/cam_dvp.sv',
     "g7 <= {rgb[10:5], rgb[10]};", "g7 <= {rgb[10:5], 1'b0};", ['cam']),
    ('cam_short_counts_ready', 'rtl/cam_dvp.sv',
     "if (good_rows == 7'(H)) begin", "if (good_rows != 7'd0) begin", ['cam']),
    ('cam_arm_keeps_running', 'rtl/cam_dvp.sv',
     "                armed <= 1'b0;\n", "", ['cam']),
    ('cam_shot_no_retry', 'rtl/cam_dvp.sv',
     "(arm_q != arm_tgl) || retry;", "(arm_q != arm_tgl);", ['cam']),
    ('cam_plane_offset', 'rtl/cam_dvp.sv',
     "wr_n == 2'd2 ? 16'(wr_base) + 16'(PLANE)", "wr_n == 2'd2 ? 16'(wr_base) + 16'(PLANE - 1)", ['cam']),
    ('vsys_eth_writes_owned_ram', 'rtl/video_eth.sv',
     "assign w_we   = own_v ? cam_we   : fr_we;", "assign w_we   = own_v ? cam_we | fr_we : fr_we;",
     ['video_sys']),
    ('vsys_grant_during_write', 'rtl/video_eth.sv',
     "assign disp_gnt = disp_req && !(|w_we);", "assign disp_gnt = disp_req;", ['video_sys']),
    ('vsys_eth_ready_while_owned', 'rtl/video_eth.sv',
     "if (frame_tgl != frame_tgl_q && !cam_own) begin", "if (frame_tgl != frame_tgl_q) begin", ['video_sys']),
]


def copy_repo(dst):
    """The working tree as it is (tracked + new files, and the core submodule)."""
    if os.path.exists(dst):
        shutil.rmtree(dst)

    def ls(cwd):
        return subprocess.run(['git', 'ls-files', '-co', '--exclude-standard'], cwd=cwd, check=True,
                              capture_output=True, text=True).stdout.split('\n')
    files = ls(ROOT) + ['ip/riscv-core/' + f for f in ls(os.path.join(ROOT, 'ip', 'riscv-core'))]
    for f in files:
        src = os.path.join(ROOT, f)
        if not f or not os.path.isfile(src):
            continue
        os.makedirs(os.path.dirname(os.path.join(dst, f)), exist_ok=True)
        shutil.copy2(src, os.path.join(dst, f))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--keep', action='store_true', help='keep the copy and its logs')
    a = ap.parse_args()
    todo = MUTANTS
    if a.only:
        names = a.only.split(',')
        todo = [m for m in MUTANTS if m[0] in names]
    if a.list:
        for m in todo:
            print(f'{m[0]:22s} {m[1]:28s} {",".join(m[4])}')
        return 0
    work = os.path.join(ROOT, 'dv', 'build', 'mutate')
    copy_repo(work)
    survived, results = [], []
    for name, path, old, new, targets in todo:
        f = os.path.join(work, path)
        src = open(f).read()
        if src.count(old) != 1:
            print(f'{name}: the original text is not in {path} exactly once - stale mutant')
            survived.append(name)
            continue
        open(f, 'w').write(src.replace(old, new))
        killed_by = None
        t0 = time.time()
        for t in targets:
            log = os.path.join(work, 'dv', f'mutant_{name}_{t}.log')
            xml = os.path.join(work, 'dv', 'results', f'{t}.xml')
            if os.path.exists(xml):
                os.remove(xml)
            with open(log, 'w') as lf:
                r = subprocess.run(['make', '-C', os.path.join(work, 'dv'), t, 'SEED=1'],
                                   stdout=lf, stderr=subprocess.STDOUT,
                                   env=dict(os.environ, N_SHAPES='30', N_ERRORS='200', N_ITEMS='6'))
            if r.returncode != 0:
                # only a failing test or a failing assertion (its $stop ends the sim before the
                # results are written) kills a mutant: a mutant that doesn't build tests nothing
                if (os.path.exists(xml) and '<failure' in open(xml).read()) or \
                        'Assertion failed' in open(log).read():
                    killed_by = t
                else:
                    killed_by = None
                    print(f'{name}: {t} did not build or run (see {log}) - broken mutant', flush=True)
                break
        open(f, 'w').write(src)
        dt = time.time() - t0
        status = f'killed by {killed_by}' if killed_by else 'SURVIVED'
        print(f'{name:22s} {status:22s} {dt:6.0f} s', flush=True)
        results.append((name, killed_by))
        if not killed_by:
            survived.append(name)
    print(f'{len(todo) - len(survived)}/{len(todo)} mutants killed')
    if not a.keep:
        shutil.rmtree(work, ignore_errors=True)
    return 1 if survived else 0


if __name__ == '__main__':
    sys.exit(main())
