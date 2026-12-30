#!/usr/bin/env python3
"""Inject known bugs into a private copy of the RTL and check the formal proofs catch them.

Each mutant names the sby task that must fail. A mutant that passes means a proof has a blind
spot (often an assumption that is too strong). Three of these are real bugs formal found;
the rest are the kind of slip a one-character edit makes.

    python3 formal/mutate.py [jobs [mutant ...]]
"""
import concurrent.futures as cf
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# name: (rtl file, old, new, "dir/file.sby:task" that must fail)
MUTANTS = {
    "array_skew_short": ("accel/pe_array.sv",
        "for (int t = 1; t < d; t++) a_sr[t] <= a_sr[t-1];",
        "for (int t = 1; t < d; t++) a_sr[t] <= (t == 2) ? a_sr[t] : a_sr[t-1];",
        "pe_array/pe_array.sby:prove_4x4"),
    "pe_no_load": ("accel/pe.sv",
        "acc   <= load ? bias : acc + 32'(prod);", "acc   <= load ? bias + 32'(prod) : acc + 32'(prod);",
        "pe_array/pe_array.sby:prove_2x3"),
    "requant_logical_shift": ("accel/requant.sv",
        "q3    <= $signed({prod2, 1'b0}) >>> s;", "q3    <= $signed({prod2, 1'b0}) >> s;",
        "requant/requant.sby:prove"),
    "requant_no_round": ("accel/requant.sv",
        "else                                       y <= q3p1[8:1];",
        "else                                       y <= q3[8:1];",
        "requant/requant.sby:prove"),
    "requant_sat_off_by_one": ("accel/requant.sv",
        "if (q3 >= 49'sd255)", "if (q3 >= 49'sd256)",
        "requant/requant.sby:prove"),
    "pipe_early_capture": ("accel/pe_array_pipe.sv",
        "if (f_d) shadow[i][j] <= acc;", "if (f_h[i][j]) shadow[i][j] <= acc;",
        "pe_array/pe_array.sby:pipe_prove_2x3"),
    "pipe_drop_first_product": ("accel/pe_array_pipe.sv",
        "acc         <= (f_d ? bias[j] : acc) + 32'(prod);", "acc         <= f_d ? bias[j] : acc + 32'(prod);",
        "pe_array/pe_array.sby:pipe_prove_2x3"),
    "engine_pipe_early_drain": ("accel/accel_engine.sv",
        "for (int t = 1; t < DL; t++) dl_v[t] <= dl_v[t-1];",
        "for (int t = 2; t < DL; t++) dl_v[t] <= dl_v[t-1];\n                dl_v[1] <= first_issue && have_prev;",
        "accel_engine/accel_engine.sby:bmc_small_pipe"),
    "engine_pipe_short_period": ("accel/accel_engine.sv",
        "localparam int P_MIN     = (COLS > RD_LAT + N - 1) ? COLS : RD_LAT + N - 1;",
        "localparam int P_MIN     = (COLS > RD_LAT + N - 1) ? COLS - 4 : RD_LAT + N - 1;",
        "accel_engine/accel_engine.sby:prove_big"),
    "engine_pipe_no_push": ("accel/accel_engine.sv",
        "st   <= PIPE ? PUSH : FLUSH;", "st   <= FLUSH;",
        "accel_engine/accel_engine.sby:bmc_small_pipe"),
    "engine_short_wait": ("accel/accel_engine.sv",
        "localparam int WAIT_CYC  = RD_LAT + ARRAY_LAT - 1;", "localparam int WAIT_CYC  = RD_LAT + ARRAY_LAT - 3;",
        "accel_engine/accel_engine.sby:prove_small"),
    "engine_no_quiet_wait": ("accel/accel_engine.sv",
        "assign array_quiet = quiet_cnt >= 6'(QUIET_MIN);", "assign array_quiet = 1'b1;",
        "accel_engine/accel_engine.sby:bmc_small"),
    "engine_no_abort_flush": ("accel/accel_engine.sv",
        "        end else if (abort) begin\n            for (int t = 0; t < RQ_LAT; t++) sb_we[t] <= 1'b0;\n",
        "        end else if (1'b0) begin\n",
        "accel_engine/accel_engine.sby:bmc_small"),
    "top_start_and_rst": ("accel/accel_top.sv",
        "dat_w[0] && !dat_w[1] && !locked;", "dat_w[0] && !locked;",
        "accel_top/accel_top.sby:prove"),
    "top_unlocked_cfg": ("accel/accel_top.sv",
        "assign locked = busy || start;", "assign locked = busy;",
        "accel_top/accel_top.sby:prove"),
    # soc_bus predicts the ack from the address map: a stale map must fail the proof
    "bus_slow_rd_stale": ("soc_bus.sv",
        "(hit[S_ACT0] || hit[S_ACT1] || hit[S_WBUF] || hit[S_BIAS] ||",
        "(hit[S_ACT0] || hit[S_ACT1] || hit[S_WBUF] ||",
        "bus/fabric.sby:prove_big"),
    "bus_default_always": ("soc_bus.sv",
        "else        def_ack <= req && (hit == '0);", "else        def_ack <= req;",
        "bus/fabric.sby:prove"),
    # wait states (PR 34): only a read of a big memory in the detector build waits a cycle
    "bus_bias_read_fast": ("accel/accel_top.sv",
        "bias_ack  <= (bias_stb && (we || !BUS_REG)) || bias_rd_q;", "bias_ack  <= bias_stb || bias_rd_q;",
        "bus/fabric.sby:prove_big"),
    "bus_tx_ram_read_fast": ("video_eth.sv",
        "assign ram_rd = (sel_frame || sel_rx || sel_tx) && !we;", "assign ram_rd = (sel_frame || sel_rx) && !we;",
        "bus/fabric.sby:prove_big"),
    "bus_act_write_slow": ("accel/act_buf.sv",
        "ack     <= (stb && (we || !A_REG)) || rd_q;\n            rd_q    <= stb && !we && A_REG;",
        "ack     <= (stb && !A_REG) || rd_q;\n            rd_q    <= stb && A_REG;",
        "bus/fabric.sby:prove_big"),
    # a fast register window starts waiting, and a big memory acks its read twice
    "bus_eth_regs_slow": ("video_eth.sv",
        "assign ram_rd = (sel_frame || sel_rx || sel_tx) && !we;",
        "assign ram_rd = (sel_frame || sel_rx || sel_tx || sel_regs) && !we;",
        "bus/fabric.sby:prove_big"),
    "bus_wbuf_double_ack": ("accel/accel_top.sv",
        "wbuf_rd_q <= wbuf_stb && !we && BUS_REG;",
        "wbuf_rd_q <= (wbuf_stb && !we && BUS_REG) || (wbuf_rd_q && !wbuf_ack);",
        "bus/fabric.sby:prove_big"),
    # registered RAM reads in the learning and language-model builds (guide 58): the map
    # forgetting slot 8, or a slave answering on the first cycle, must fail
    "bus_rdreg_snd_fast": ("soc_bus.sv",
        "((LLM || LEARN) && hit[S_SND])));", "1'b0));",
        "bus/fabric.sby:prove_llm"),
    "bus_rdreg_odl_fast": ("../learn/rtl/odl.sv",
        "ack  <= (stb && we) || rd_q;", "ack  <= stb;",
        "bus/fabric.sby:prove_learn"),
    "bus_rdreg_rom_fast": ("image_rom.sv",
        "ack  <= (stb && (we || !RD_REG)) || rd_q;", "ack  <= stb || rd_q;",
        "bus/fabric.sby:prove_llm"),
    "bus_rdreg_mve_fast": ("../llm/rtl/mve.sv",
        "ack  <= (stb && we) || rd_q;", "ack  <= stb;",
        "bus/fabric.sby:prove_llm"),
    "bus_rdreg_act_unreg": ("accel/act_buf.sv",
        "rd_q    <= stb && !we && A_REG;", "rd_q    <= stb && !we && RD_REG;",
        "bus/fabric.sby:prove_learn"),
    "uart_short_bit": ("uart.sv",
        "                tx_cnt <= CW'(DIV - 1);", "                tx_cnt <= CW'(DIV - 2);",
        "uart/uart.sby:prove"),
    "uart_full_off_by_one": ("uart.sv",
        "assign tx_full  = (tx_wp - tx_rp) == (AW+1)'(FIFO_DEPTH);",
        "assign tx_full  = (tx_wp - tx_rp) == (AW+1)'(FIFO_DEPTH + 1);",
        "uart/uart.sby:bmc"),
    "uart_irq_late": ("uart.sv",
        "assign irq      = (irq_en[0] && !rx_empty)",
        "logic rx_late;\n    always_ff @(posedge clk) rx_late <= !rx_empty;\n    assign irq      = (irq_en[0] && rx_late)",
        "uart/uart.sby:prove"),
    "uart_tx_irq_full": ("uart.sv",
        "(irq_en[1] && tx_used <= (AW+1)'(FIFO_DEPTH / 2))", "(irq_en[1] && !tx_full)",
        "uart/uart.sby:prove"),
    "sa_os_short_wait": ("systolic/gemm_os.sv",
        "localparam int WAIT_CYC = LAT + 1;", "localparam int WAIT_CYC = LAT;",
        "systolic/gemm.sby:os_333"),
    "sa_pipe_early_capture": ("systolic/os_pipe_array.sv",
        "                if (f_d) begin", "                if (f_h[i][j]) begin",
        "systolic/gemm.sby:pipe_333"),
    "sa_pipe_early_drain": ("systolic/gemm_os.sv",
        "localparam int TRIG = R + 2;", "localparam int TRIG = R + 1;",
        "systolic/gemm.sby:pipe_333"),
    "sa_ws_late_swap": ("systolic/ws_array.sv",
        "if (s_h[i][j]) w_act <= w_sh;", "if (s_h[i][j+1]) w_act <= w_sh;",
        "systolic/gemm.sby:ws_333"),
    "sa_ws_late_weights": ("systolic/gemm_ws.sv",
        "|| (st == RUN && pc == 16'(C - 2) && !last_tile);", "|| (st == RUN && pc == 16'(C - 1) && !last_tile);",
        "systolic/gemm.sby:ws_k1"),
    "sa_ws_no_bypass": ("systolic/gemm_ws.sv",
        "assign old = byp ? byp_data : o_q;", "assign old = o_q;",
        "systolic/gemm.sby:ws_m1"),
    "sa_pipe_period_no_r": ("systolic/gemm_os.sv",
        "period <= (cfg_k > 12'(R) && cfg_k > 12'(C)) ? cfg_k : (R > C ? 12'(R) : 12'(C));",
        "period <= (cfg_k > 12'(C)) ? cfg_k : 12'(C);",
        "systolic/gemm.sby:pipe_r4c2_k3"),
    "sa_ws_period_no_r": ("systolic/gemm_ws.sv",
        "period <= (cfg_m > 16'(R) && cfg_m > 16'(C)) ? cfg_m : (R > C ? 16'(R) : 16'(C));",
        "period <= (cfg_m > 16'(C)) ? cfg_m : 16'(C);",
        "systolic/gemm.sby:ws_r4c2_m3"),
    # the search-and-rescue payload: the release interlock and the Lepton receiver
    "drop_no_safe_check": ("drop_guard.sv",
        "end else if (!safe || (arm_wr && wdata == 32'd0)) begin",
        "end else if (arm_wr && wdata == 32'd0) begin",
        "drop/drop.sby:prove"),
    "drop_fire_from_disarmed": ("drop_guard.sv",
        "2'd0: if (arm_wr && wdata == ARM_KEY) begin",
        "2'd0: if (fire_wr && wdata == FIRE_KEY) begin state <= 2'd2; timer <= TW'(OPEN_CYC - 1); end else if (arm_wr && wdata == ARM_KEY) begin",
        "drop/drop.sby:prove"),
    "drop_stays_armed": ("drop_guard.sv",
        "            2'd2: if (timer == '0) state <= 2'd0;",
        "            2'd2: if (timer == '0) state <= 2'd1;",
        "drop/drop.sby:prove"),
    "vospi_crc_no_resync": ("lepton_vospi.sv",
        """                                    crc_err   <= 1'b1;
                                    seg_abort <= 1'b1;
                                    in_seg    <= 1'b0;
                                    state     <= RESYNC;""",
        """                                    crc_err   <= 1'b1;
                                    seg_abort <= 1'b1;
                                    in_seg    <= 1'b0;""",
        "vospi/vospi.sby:prove"),
    "vospi_short_resync": ("lepton_vospi.sv",
        "else if (rs_cnt != '0) rs_cnt <= rs_cnt - 1'b1;",
        "else if (rs_cnt > 1) rs_cnt <= rs_cnt - 2'd2;",
        "vospi/vospi.sby:prove"),
    # a CPU reset with reads in flight (guide 37): their answers must not reach the CPU
    "arb_no_orphan_drop": ("ddr/ddr_arb.sv",
        "assign b_rvalid = r_valid &&  own_b && b_orphans == '0 && b_rst_n;",
        "assign b_rvalid = r_valid &&  own_b && b_rst_n;",
        "ddr_arb/ddr_arb.sby:prove"),
    "arb_orphans_off_by_one": ("ddr/ddr_arb.sv",
        "b_orphans <= b_out - (PW+1)'(r_valid && own_b);", "b_orphans <= b_out;",
        "ddr_arb/ddr_arb.sby:prove"),
    # the language model's matrix engine (guide 46): llm/rtl, named from rtl/
    "mve_inflight_le": ("../llm/rtl/mve.sv",
        "assign rd_issue = st == S_MV && !i_done && inflight < FW'(MAXF) && ddr_c_ready;",
        "assign rd_issue = st == S_MV && !i_done && inflight <= FW'(MAXF) && ddr_c_ready;",
        "mve/mve.sby:prove"),
    "mve_row_stride_from_beat": ("../llm/rtl/mve.sv",
        "                            i_addr     <= i_row_addr + AW'(stride_q >> 4);",
        "                            i_addr     <= i_addr + AW'(stride_q >> 4);",
        "mve/mve.sby:prove"),
    "mve_end_early": ("../llm/rtl/mve.sv",
        "if (y_we && w_row == rows_q - 1) st <= S_IDLE;", "if (y_we && w_row == rows_q - 2) st <= S_IDLE;",
        "mve/mve.sby:prove"),
    "mve_store_drops_held": ("../llm/rtl/mve.sv",
        "                S_ST_WR: begin          // write the gathered word, then merge the byte in hand\n                    cyc_last <= cyc_last + 1;\n                    if (ddr_c_ready) begin",
        "                S_ST_WR: begin          // write the gathered word, then merge the byte in hand\n                    cyc_last <= cyc_last + 1;\n                    if (1'b1) begin",
        "mve/mve.sby:prove"),
    # the microSD controller (guide 44): sd/rtl, named from rtl/
    "sd_crc7_poly": ("../sd/rtl/sd_pkg.sv",
        "if (fb) c = c ^ 7'h09;", "if (fb) c = c ^ 7'h11;",
        "sd/sd_spi.sby:prove"),
    "sd_mosi_on_rise": ("../sd/rtl/sd_spi.sv",
        "if (sck_q) begin                       // the falling edge: the bit ends",
        "if (!sck_q) begin",
        "sd/sd_spi.sby:prove"),
    "sd_arg_live": ("../sd/rtl/sd_spi.sv",
        "3'd2:    xb_tx = c_arg[23:16];", "3'd2:    xb_tx = arg[23:16];",
        "sd/sd_spi.sby:prove"),
    "sd_wcrc_short": ("../sd/rtl/sd_spi.sv",
        "if (st == S_WDATA)                   crc16 <= crc16_byte(crc16, xb_tx);",
        "if (st == S_WDATA && cnt != dlast)   crc16 <= crc16_byte(crc16, xb_tx);",
        "sd/sd_spi.sby:prove"),
    "sd_wlen_short": ("../sd/rtl/sd_spi.sv",
        "                    S_WDATA: begin\n                        if (cnt == dlast) begin",
        "                    S_WDATA: begin\n                        if (cnt == dlast - 10'd1) begin",
        "sd/sd_spi.sby:prove"),
    "sd_ncr_forever": ("../sd/rtl/sd_spi.sv",
        "if (cnt == 10'(NCR_MAX - 1)) begin", "if (cnt == 10'(NCR_MAX + 7)) begin",
        "sd/sd_spi.sby:prove"),
    "sd_abort_midbyte": ("../sd/rtl/sd_spi.sv",
        "assign abort   = busy && ((abort_pend && !xb_busy)", "assign abort   = busy && ((abort_pend)",
        "sd/sd_spi.sby:prove"),
    "sd_rcrc_ignored": ("../sd/rtl/sd_spi.sv",
        "if ({crc_rx[7:0], xb_rx} != crc16) err[E_DCRC - 8] <= 1'b1;",
        "if ({crc_rx[7:0], xb_rx} != crc16 && xb_rx[0]) err[E_DCRC - 8] <= 1'b1;",
        "sd/sd_spi.sby:prove"),
    # the CPU's Ethernet controller (guide 45): nic/rtl, named from rtl/
    "nic_rx_ignores_full": ("../nic/rtl/nic.sv",
        "rx_on    <= cfg_2[CTRL_RXEN] && !rx_full_e;", "rx_on    <= cfg_2[CTRL_RXEN];",
        "nic/nic.sby:prove"),
    "nic_tx_ignores_full": ("../nic/rtl/nic.sv",
        "assign tx_bad   = tx_full || ", "assign tx_bad   = ",
        "nic/nic.sby:prove"),
    "nic_rx_binary_ptr": ("../nic/rtl/nic.sv",
        "rx_wp_g <= rgray(rx_wp + (RA+1)'(1));", "rx_wp_g <= rx_wp + (RA+1)'(1);",
        "nic/nic.sby:prove"),
    "nic_tx_sends_empty": ("../nic/rtl/nic.sv",
        "assign t_start = !t_go && tx_rp != tx_wp_e;", "assign t_start = !t_go;",
        "nic/nic.sby:prove"),
    "nic_rx_write_ignores_on": ("../nic/rtl/nic.sv",
        ".w_clk (eth_clk), .w_en (rx_on && r_bv),", ".w_clk (eth_clk), .w_en (r_bv),",
        "nic/nic.sby:prove"),
    "nic_pop_when_empty": ("../nic/rtl/nic.sv",
        "assign rx_pop   = wr_reg && ra == R_RXPOP && rx_rdy;", "assign rx_pop   = wr_reg && ra == R_RXPOP;",
        "nic/nic.sby:prove"),
    # the secure boot unit (guide 49): sboot/rtl, named from rtl/
    "sb_lock_reopens": ("../sboot/rtl/sbu.sv",
        "assign wr_ok = wr && !locked;", "assign wr_ok = wr && !(locked && a == 10'h050);",
        "sbu/sbu.sby:lock"),
    "sb_dbg_unverified": ("../sboot/rtl/sbu.sv",
        "dbg      <= dat_w[1] && dat_w[0] && DBG_OK;", "dbg      <= dat_w[1] && DBG_OK;",
        "sbu/sbu.sby:lock"),
    "sb_dbg_ok_ignored": ("../sboot/rtl/sbu.sv",
        "dbg      <= dat_w[1] && dat_w[0] && DBG_OK;", "dbg      <= dat_w[1] && dat_w[0];",
        "sbu/sbu.sby:lock_prod"),
    "sb_k17_typo": ("../sboot/rtl/sha256_core.sv",
        "6'd17: k_of = 32'hefbe4786;", "6'd17: k_of = 32'hefbe4787;",
        "sbu/sbu.sby:engine"),
    "sb_hkw_wrong_word": ("../sboot/rtl/sha256_core.sv",
        "hkw <= g + k_next + w[1];", "hkw <= g + k_next + w[2];",
        "sbu/sbu.sby:engine"),
    "sb_chain_pad_len": ("../sboot/rtl/sbu.sv",
        "j_cur, tmp, 8'h80, 32'd0, 32'd440};", "j_cur, tmp, 8'h80, 32'd0, 32'd448};",
        "sbu/sbu.sby:engine"),
    "sb_m_write_while_busy": ("../sboot/rtl/sbu.sv",
        "    always_ff @(posedge clk)\n        if (wr && !mbusy) begin\n            if (a[9:4] == 6'h01)",
        "    always_ff @(posedge clk)\n        if (wr) begin\n            if (a[9:4] == 6'h01)",
        "sbu/sbu.sby:engine"),
    "gp_pop_keeps_dead": ("../gpu/rtl/gp_simt.sv",
        "mask_n = top_mask & alive;", "mask_n = top_mask;",
        "gp_simt/gp_simt.sby:prove_any"),
    "gp_exit_keeps_mask": ("../gpu/rtl/gp_simt.sv",
        "alive_n = alive & ~mask; mask_n = '0;", "alive_n = alive & ~mask; mask_n = mask;",
        "gp_simt/gp_simt.sby:prove_any"),
    "gp_overflow_late": ("../gpu/rtl/gp_simt.sv",
        "pre.fits  = 6'(sp) + 6'(npush) <= 6'(D);", "pre.fits  = 6'(sp) + 6'(npush) <= 6'(D) + 6'd1;",
        "gp_simt/gp_simt.sby:prove_any"),
    "gp_split_all_fall_through": ("../gpu/rtl/gp_simt.sv",
        "if (nlive)      begin pc_n = npc;    mask_n = n; end",
        "if (nlive)      begin pc_n = npc;    mask_n = mask; end",
        "gp_simt/gp_simt.sby:prove_p1"),
    "gp_wait_wrong_join": ("../gpu/rtl/gp_simt.sv",
        "e1_rpc = {1'b0, reconv};", "e1_rpc = rpc;",
        "gp_simt/gp_simt.sby:prove_p1"),
    "gp_pop_keeps_sp": ("../gpu/rtl/gp_simt.sv",
        "rpc_n = top_rpc; sp_n = sp - 5'd1;", "rpc_n = top_rpc;",
        "gp_simt/gp_simt.sby:prove_any"),
    "gp_no_join_entry": ("../gpu/rtl/gp_simt.sv",
        "pre.needx = {1'b0, reconv} != rpc;", "pre.needx = 1'b0;",
        "gp_simt/gp_simt.sby:prove_p2"),
    # the real one, found by stab's core tests: me_idle falls a clock after me_start, so the
    # controller took a second FULL buffer in that clock
    "sr_take_early": ("../sr/rtl/sr_conv.sv",
        "assign take = lw_ok && inflight <= 2'd1", "assign take = lw_ok && inflight <= 2'd2",
        "sr_conv/sr_conv.sby:prove_l1"),
    "sr_ring_ahead": ("../sr/rtl/sr_conv.sv",
        "wy <= ly + YW'(2);", "wy <= ly + YW'(3);", "sr_conv/sr_conv.sby:prove_l1"),
    "sr_read_unwritten": ("../sr/rtl/sr_conv.sv",
        "(wy == YW'(fr) && wx > fc)", "(wy == YW'(fr) && wx >= fc)", "sr_conv/sr_conv.sby:prove_l1"),
    "sr_rq_over_output": ("../sr/rtl/sr_conv.sv",
        "if (ob_full && !rq_on && !out_valid && !rq_last_out)", "if (ob_full && !rq_on && !rq_last_out)",
        "sr_conv/sr_conv.sby:prove_l1"),
    "sr_out_unheld": ("../sr/rtl/sr_conv.sv",
        "if (out_fire) out_valid <= 1'b0;", "if (out_valid) out_valid <= 1'b0;", "sr_conv/sr_conv.sby:prove_c2"),
    "sr_extra_row": ("../sr/rtl/sr_conv.sv",
        "if (ly == YW'(H - 1)) frame_on <= 1'b0;", "if (ly == YW'(H)) frame_on <= 1'b0;",
        "sr_conv/sr_conv.sby:prove_c2"),
    "vs_take_twice": ("../stab/rtl/vs_bufctl.sv",
        "if (me_idle && !me_start)", "if (me_idle)",
        "vs_bufctl/vs_bufctl.sby:prove"),
    "vs_close_keeps_full": ("../stab/rtl/vs_bufctl.sv",
        "if (nst[i] == B_FULL) begin nst[i] = B_FREE; dfull = 1'b1; end",
        "if (nst[i] == B_FULL) begin dfull = 1'b1; end",
        "vs_bufctl/vs_bufctl.sby:prove"),
    "vs_done_oldest_wins": ("../stab/rtl/vs_bufctl.sv",
        "if (nst[i] == B_DONE) begin nst[i] = B_FREE; ddone = 1'b1; end\n                else if (nst[i] == B_PROC) nst[i] = B_DONE;",
        "if (nst[i] == B_PROC && !ddone) nst[i] = B_FREE;",
        "vs_bufctl/vs_bufctl.sby:prove"),
    "vs_swap_without_done": ("../stab/rtl/vs_bufctl.sv",
        "if (sw_hit)\n", "if (1'b1)\n",
        "vs_bufctl/vs_bufctl.sby:prove"),
    "vs_open_before_close": ("../stab/rtl/vs_bufctl.sv",
        "for (int i = NBUF - 1; i >= 0; i--) if (nst[i] == B_FREE)",
        "for (int i = NBUF - 1; i >= 0; i--) if (st[i] == B_FREE || st[i] == B_FULL)",
        "vs_bufctl/vs_bufctl.sby:prove"),
    "vs_news_of_writer": ("../stab/rtl/vs_bufctl.sv",
        "if (take) me_news <= nnews[tbuf];", "if (take) me_news <= wr_news;",
        "vs_bufctl/vs_bufctl.sby:prove"),
    "kv_tx_ignores_wire": ("../kvs/rtl/kv_tx.sv",
        "if (full[sh] && !rx_pend && !tx_wire)", "if (full[sh] && !rx_pend)",
        "kv_tx/kv_tx.sby:prove"),
    "kv_tx_seq_stuck": ("../kvs/rtl/kv_tx.sv",
        "seq <= seq + 1'b1; off <= off + 14'(PIECE);", "off <= off + 14'(PIECE);",
        "kv_tx/kv_tx.sby:prove"),
    "kv_tx_piece_long": ("../kvs/rtl/kv_tx.sv",
        "plen <= rlen > 14'(PIECE) ? 11'(PIECE) : 11'(rlen);",
        "plen <= rlen >= 14'(PIECE) ? 11'(PIECE) + 11'd1 : 11'(rlen);",
        "kv_tx/kv_tx.sby:prove"),
    "kv_tx_last_early": ("../kvs/rtl/kv_tx.sv",
        "assign s_tlast  = b == plen + 11'd7;", "assign s_tlast  = b == plen + 11'd6;",
        "kv_tx/kv_tx.sby:prove"),
    "kv_tx_total_in_seq": ("../kvs/rtl/kv_tx.sv",
        "11'd3:   s_tdata = {5'd0, seq};", "11'd3:   s_tdata = {5'd0, ntot[sh]};",
        "kv_tx/kv_tx.sby:prove"),
    "kv_rx_drop_any_port": ("../kvs/rtl/kv_rx.sv",
        "if (m_tuser.dport == PORT && full[wslot]) ev_drop <= 1'b1;",
        "if (full[wslot]) ev_drop <= 1'b1;",
        "kv_rx/kv_rx.sby:prove2"),
    "kv_rx_write_full_slot": ("../kvs/rtl/kv_rx.sv",
        "(m_tuser.dport == PORT && !full[wslot])", "(m_tuser.dport == PORT)",
        "kv_rx/kv_rx.sby:prove2"),
    "kv_rx_no_total_check": ("../kvs/rtl/kv_rx.sv",
        "11'd5: if (m_tdata != 8'd1) hdr_ok <= 1'b0;", "11'd5: ;",
        "kv_rx/kv_rx.sby:prove2"),
    "kv_rx_len_short": ("../kvs/rtl/kv_rx.sv",
        "len[wslot]  <= cnt - 11'd7;", "len[wslot]  <= cnt - 11'd8;",
        "kv_rx/kv_rx.sby:prove2"),
    "kv_rx_short_header": ("../kvs/rtl/kv_rx.sv",
        "if (cnt >= 11'd7 && hdr_ok)", "if (cnt >= 11'd6 && hdr_ok)",
        "kv_rx/kv_rx.sby:prove2"),
}


def run(name):
    f, old, new, spec = MUTANTS[name]
    sby, task = spec.split(":")
    tmp = tempfile.mkdtemp(prefix=f"mut_{name}_")
    shutil.copytree(os.path.join(ROOT, "rtl"), os.path.join(tmp, "rtl"))
    # the fabric reads the sound tracker's beamformer sources and tables too
    for d in ("rtl", "mem"):
        shutil.copytree(os.path.join(ROOT, "beamformer", d), os.path.join(tmp, "beamformer", d))
    # and the keyword spotter's and spectrogram's packages and configs (kws build)
    for blk in ("kws", "spectro", "sd", "nic", "netstack", "llm", "learn", "sboot", "gpu", "stab", "kvs", "sr"):
        shutil.copytree(os.path.join(ROOT, blk, "rtl"), os.path.join(tmp, blk, "rtl"))
    shutil.copytree(HERE, os.path.join(tmp, "formal"),
                    ignore=shutil.ignore_patterns("*_prove*", "*_cover*", "*_bmc*", "*_loopback*",
                                                  "sbu_lock", "sbu_engine"))
    p = os.path.join(tmp, "rtl", f)
    s = open(p).read()
    assert old in s, f"{name}: pattern not found in {f}"
    open(p, "w").write(s.replace(old, new, 1))
    d, fn = os.path.split(os.path.join(tmp, "formal", sby))
    r = subprocess.run(["sby", "-f", fn, task], cwd=d, capture_output=True, text=True)
    m = re.findall(r"DONE \((\w+)", r.stdout)
    fails = re.findall(r"failed assertion \S+\.(\S+) at", r.stdout)
    shutil.rmtree(tmp)
    st = m[-1] if m else "ERROR"
    return name, spec, st, (fails[0] if fails else "")


jobs = int(sys.argv[1]) if len(sys.argv) > 1 else 4
only = sys.argv[2:]
names = [n for n in MUTANTS if not only or n in only]
missed = 0
with cf.ThreadPoolExecutor(jobs) as ex:
    for name, spec, st, what in ex.map(run, names):
        # FAIL: a counterexample from reset. UNKNOWN with a named assertion: the proof no longer
        # goes through (its induction step breaks on that property) but the bug sits deeper than
        # the base case looks, e.g. a whole 164-byte Lepton packet. Either way the proof catches it.
        ok = st == "FAIL" or (st == "UNKNOWN" and what != "")
        missed += not ok
        tag = "caught" if st == "FAIL" else "caught(induction)" if ok else "MISSED(" + st + ")"
        print(f"{tag:18s} {name:24s} {spec:45s} {what}", flush=True)
print(f"\n{len(names) - missed}/{len(names)} mutants caught")
sys.exit(1 if missed else 0)
