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
    ('uart_no_overrun', 'rtl/uart.sv',
     "if (rx_full) overrun <= 1'b1;", "if (1'b0) overrun <= 1'b1;", ['uart']),
    ('uart_pop_empty', 'rtl/uart.sv',
     "assign pop_rx  = stb && !we && off == 1'b0 && !rx_empty;",
     "assign pop_rx  = stb && !we && off == 1'b0;", ['uart']),
    ('uart_txfull_bit', 'rtl/uart.sv',
     "{28'd0, tx_empty && !tx_busy, overrun, tx_full, !rx_empty}",
     "{28'd0, tx_empty && !tx_busy, overrun, tx_empty, !rx_empty}", ['uart']),
    ('uart_stop_ignored', 'rtl/uart.sv',
     "if (rx_s2) begin\n                        rx_push <= 1'b1;",
     "if (1'b1) begin\n                        rx_push <= 1'b1;", ['uart']),
    ('uart_clear_any_lane', 'rtl/uart.sv',
     "if (stb && we && off == 1'b1 && sel[0] && dat_w[2]) overrun <= 1'b0;",
     "if (stb && we && off == 1'b1 && dat_w[2]) overrun <= 1'b0;", ['uart']),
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
    # the detector build (BIG): the bus-level read-twice path, its map, the board tops
    ('big_act_sel_any_cycle', 'rtl/accel/act_buf.sv',
     "if (stb) a_grp_q <= a_grp;", "a_grp_q <= a_grp;", ['fabric_big']),
    ('big_wbuf_half_any_cycle', 'rtl/accel/accel_top.sv',
     "if (wbuf_stb) wbuf_hi_q <= adr[2];", "wbuf_hi_q <= adr[2];", ['fabric_big']),
    ('big_act_window', 'rtl/soc_pkg.sv',
     "'{12, 12, 16, 16, 18, 20, 11, 8}", "'{12, 12, 15, 16, 18, 20, 11, 8}", ['bus_big', 'fabric_big']),
    ('big_video_window', 'rtl/soc_pkg.sv',
     "'{12, 12, 16, 16, 18, 20, 11, 8}", "'{12, 12, 16, 16, 18, 19, 11, 8}", ['bus_big', 'fabric_big']),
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
     "'{12, 12, 13, 13, 13, 17, 8, 8}", "'{12, 12, 13, 13, 13, 17, 9, 8}", ['bus', 'fabric']),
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
     "|| w_end > 23'd1024 || b_end > 10'd64", "|| w_end > 23'd1024 || b_end > 10'd65", ['accel']),
    ('accel_w_end_check', 'rtl/accel/accel_engine.sv',
     "|| w_end > 23'd1024 || b_end > 10'd64", "|| w_end > 23'd1025 || b_end > 10'd64", ['accel']),
    ('accel_out_check', 'rtl/accel/accel_engine.sv',
     "out_bytes > 24'd8192", "out_bytes >= 24'd8192", ['accel']),     # 8193 B is not a reachable size
    ('accel_raw_cout', 'rtl/accel/accel_engine.sv',
     "cfg_cout > 8'd16", "cfg_cout > 8'd17", ['accel']),
    ('accel_flush_short', 'rtl/accel/accel_engine.sv',
     "if (wcnt == 5'(RQ_LAT + 1)) begin", "if (wcnt == 5'(RQ_LAT - 2)) begin", ['accel']),
    ('accel_abort_drain', 'rtl/accel/accel_engine.sv',
     "end else if (abort) begin\n            for (int t = 0; t < RQ_LAT; t++) sb_we[t] <= 1'b0;",
     "end else if (1'b0) begin\n            for (int t = 0; t < RQ_LAT; t++) sb_we[t] <= 1'b0;",
     ['accel']),
    ('accel_start_lock', 'rtl/accel/accel_top.sv',
     "start    <= csr_wr && off == 6'h00 && dat_w[0] && !locked;",
     "start    <= csr_wr && off == 6'h00 && dat_w[0] && !busy;", ['accel']),
    ('accel_cfg_lock', 'rtl/accel/accel_top.sv',
     "if (csr_wr && !locked) begin", "if (csr_wr && !busy) begin", ['accel']),
    ('accel_status_gap', 'rtl/accel/accel_top.sv',
     "(done_st || eng_done) && !start", "done_st && !start", ['accel']),
    ('accel_wbuf_half', 'rtl/accel/accel_top.sv',
     "assign wbuf_dat = wbuf_hi_q ? wbuf_a_q[63:32] : wbuf_a_q[31:0];",
     "assign wbuf_dat = wbuf_hi_q ? wbuf_a_q[31:0] : wbuf_a_q[63:32];", ['accel', 'fabric']),
    ('accel_soft_rst_err', 'rtl/accel/accel_top.sv',
     "            if (soft_rst) begin\n                done_st <= 1'b0;\n                err_st  <= 1'b0;",
     "            if (soft_rst) begin\n                done_st <= 1'b0;", ['accel']),
    ('act_buf_row_wrap', 'rtl/accel/act_buf.sv',
     "assign row = b_row0 + ((3'(k) < b_off) ? 10'd1 : 10'd0);",
     "assign row = b_row0 + ((3'(k) <= b_off) ? 10'd1 : 10'd0);", ['act_buf', 'accel']),
    ('requant_round', 'rtl/accel/requant.sv',
     "(prod2 + (48'sd1 <<< (s - 5'd1))) >>> s", "(prod2 + (48'sd1 <<< s)) >>> s", ['requant']),
    ('requant_relu', 'rtl/accel/requant.sv',
     "else if (relu && sh3 < 48'sd0)", "else if (relu && sh3 < -48'sd1)", ['requant']),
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
            with open(log, 'w') as lf:
                r = subprocess.run(['make', '-C', os.path.join(work, 'dv'), t, 'SEED=1'],
                                   stdout=lf, stderr=subprocess.STDOUT,
                                   env=dict(os.environ, N_SHAPES='30', N_ERRORS='200', N_ITEMS='6'))
            if r.returncode != 0:
                killed_by = t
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
