#!/usr/bin/env python3
"""Inject known bugs into a private copy of netstack/rtl and check the formal proofs catch them.

Each mutant names the sby task that must fail: the bmc tasks, which search from reset for a
real trace that breaks a property (an induction failure alone could be an unreachable state).
A mutant that passes means a proof has a blind spot (often an assumption that is too strong,
or a property that says less than it seems).

    python3 netstack/formal/mutate.py [jobs [mutant ...]]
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
    "crc_poly": ("net_pkg.sv", "32'hEDB8_8320", "32'hEDB8_8321", "crc/crc.sby:prove"),
    "csum_no_fold": ("net_pkg.sv", "return s[15:0] + {15'd0, s[16]};", "return s[15:0];",
        "csum/csum.sby:bmc"),
    "tx_sfd_early": ("rmii_tx.sv", "txd_o <= (n == 11'd7 && d == 2'd3) ? 2'b11 : 2'b01;",
        "txd_o <= (n == 11'd6 && d == 2'd3) ? 2'b11 : 2'b01;", "rmii/rmii.sby:bmc"),
    "tx_short_gap": ("rmii_tx.sv", "if (n == 11'd11) begin st <= IDLE; done <= 1'b1; end",
        "if (n == 11'd10) begin st <= IDLE; done <= 1'b1; end", "rmii/rmii.sby:bmc"),
    "tx_no_pad": ("rmii_tx.sv", "last  <= (len < 11'(MIN_LEN) ? 11'(MIN_LEN) : len) - 11'd1;",
        "last  <= len - 11'd1;", "rmii/rmii.sby:bmc"),
    "rx_double_count": ("rmii_rx.sv", "if (n != 11'h7FF) n <= n + 11'd1;",
        "if (n != 11'h7FF) n <= n + 11'd2;", "rmii/rmii.sby:bmc"),
    "eng_start_busy": ("net_engine.sv", "assign tx_start = st == SEND && !tx_busy;",
        "assign tx_start = st == SEND;", "engine/engine.sby:bmc"),
    "eng_no_swap": ("net_engine.sv", "tb_half <= !tb_half;", "tb_half <= tb_half;",
        "engine/engine.sby:bmc"),
    "eng_last_late": ("net_engine.sv", "j_last <= 11'(UDP_PAY - 1) + cd.len;",
        "j_last <= 11'(UDP_PAY) + cd.len;", "engine/engine.sby:bmc"),
    "eng_tcp_no_opts": ("net_engine.sv", "i      <= 11'(L4) + {5'd0, cd.doff, 2'b00};",
        "i      <= 11'(TCP_PAY);", "engine/engine.sby:bmc"),
    "eng_tcp_empty_last": ("net_engine.sv", "(cd.len == '0 ? 11'd0 : cd.len - 11'd1);",
        "(cd.len - 11'd1);", "engine/engine.sby:bmc"),
    "eng_tcp_busy_deliver": ("net_engine.sv", "(k == K_TCP && (ts_tvalid || !tm_tready))",
        "(k == K_TCP && ts_tvalid)", "engine/engine.sby:bmc"),
    "eng_tcp_nodata_kept": ("net_engine.sv", "assign pay_keep = j_len < pay_max && !(jk == TX_TCP && j_nodata);",
        "assign pay_keep = j_len < pay_max;", "engine/engine.sby:bmc"),
    "eng_early_rel": ("net_engine.sv", "if (st == COPY && !cv && i == 11'(L4) + j_len)      rel = 1'b1;",
        "if (st == COPY && i == 11'(L4) + j_len)             rel = 1'b1;", "engine/engine.sby:bmc"),
    "eng_wrong_byte": ("net_engine.sv", "assign rb_addr  = {j_slot, i};",
        "assign rb_addr  = {j_slot, i + 11'd1};", "engine/engine.sby:bmc"),
    "echo_no_b0": ("udp_echo.sv", "assign s_tdata = (k == 11'd0) ? b0 : rd_q;", "assign s_tdata = rd_q;",
        "echo/echo.sby:bmc"),
    "echo_wrong_port": ("udp_echo.sv", "dport: m_tuser.sport", "dport: m_tuser.dport",
        "echo/echo.sby:bmc"),
    "echo_no_prefetch": ("udp_echo.sv", "assign raddr   = tx_beat ? k + 11'd1 : k;",
        "assign raddr   = k;", "echo/echo.sby:bmc"),
    "rx_arp_in_slot": ("net_rx.sv", "kind != K_NONE && !arp_kind;", "kind != K_NONE;",
        "netrx/netrx.sby:bmc"),
    "rx_arp_overwrite": ("net_rx.sv", "arp_kind && (!arp_pend || arp_rel);", "arp_kind;",
        "netrx/netrx.sby:bmc"),
    "rx_write_full": ("net_rx.sv", "wok   <= pend_n != 2'b11;", "wok   <= 1'b1;",
        "netrx/netrx.sby:bmc"),
    "clk_carry_no_sec": ("ptp_clock.sv", "sec_new = sec_new + 48'd1;", "sec_new = sec_new;",
        "ptpclk/ptpclk.sby:bmc"),
    "clk_fold_late": ("ptp_clock.sv", "assign carry  = ns_new >= BILLION;",
        "assign carry  = ns_new > BILLION;", "ptpclk/ptpclk.sby:bmc"),
    "clk_pps_on_step": ("ptp_clock.sv", "pps       <= carry && !step;", "pps       <= carry;",
        "ptpclk/ptpclk.sby:bmc"),
    "srv_answer_rst": ("tcp_server.sv", "if (f_rst) begin", "if (1'b0) begin", "tcpsrv/tcpsrv.sby:bmc"),
    "srv_old_cookie": ("tcp_server.sv", "d[31:24] == ep - 8'd1", "d[31:24] == ep - 8'd2",
        "tcpsrv/tcpsrv.sby:bmc"),
    "srv_ready_wobble": ("tcp_server.sv", "assign tm_tready = st == S_RX;",
        "assign tm_tready = st == S_RX && ctr[0];", "tcpsrv/tcpsrv.sby:bmc"),
    "srv_rsp_any_offset": ("tcp_server.sv", "end else if (off == '0 && r.len != '0) begin",
        "end else if (r.len != '0) begin", "tcpsrv/tcpsrv.sby:bmc"),
    "srv_wrong_port_back": ("tcp_server.sv", "dport: r.sport", "dport: r.dport",
        "tcpsrv/tcpsrv.sby:bmc"),
    "srv_syn_seq": ("tcp_server.sv", "t_seq = cookie;", "t_seq = h;", "tcpsrv/tcpsrv.sby:bmc"),
    "srv_no_mss": ("tcp_server.sv", "mss: o_flags[SYN],", "mss: 1'b0,", "tcpsrv/tcpsrv.sby:bmc"),
    "eng_tcp_mss_short": ("net_engine.sv", "(jk == TX_TCP) ? 11'(TCP_PAY - 1) + topt :",
        "(jk == TX_TCP) ? 11'(TCP_PAY - 1) :", "engine/engine.sby:bmc"),
    "mux_switch_midway": ("net_app_mux.sv", "assign sel_b = own ? own_b : !a_s_tvalid;",
        "assign sel_b = !a_s_tvalid;", "appmux/appmux.sby:bmc"),
    "mux_tsreq_from_b": ("net_app_mux.sv", "assign s_tsreq    = !sel_b && a_s_tsreq;",
        "assign s_tsreq    = a_s_tsreq;", "appmux/appmux.sby:bmc"),
}


def run(name):
    f, old, new, spec = MUTANTS[name]
    sby, task = spec.split(":")
    tmp = tempfile.mkdtemp(prefix=f"mut_{name}_")
    shutil.copytree(os.path.join(ROOT, "rtl"), os.path.join(tmp, "rtl"))
    shutil.copytree(HERE, os.path.join(tmp, "formal"),
                    ignore=shutil.ignore_patterns("*_prove*", "*_cover*", "*_bmc*", "*_loop*"))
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
        ok = st == "FAIL"
        missed += not ok
        print(f"{'caught' if ok else 'MISSED(' + st + ')'}  {name:20s} {spec:28s} {what}", flush=True)
print(f"\n{len(names) - missed}/{len(names)} mutants caught")
sys.exit(1 if missed else 0)
