#!/usr/bin/env python3
"""Break the router (and the network interface) on purpose and check the proofs (and the random-traffic test) notice.

    python3 manycore/formal/mutate.py            every mutant
    python3 manycore/formal/mutate.py worm_any   one

Each mutant is one small edit to a copy of manycore/rtl. For each, the named proof tasks run on
the copy and must FAIL; with --sim the named random-traffic cases (dv/test_noc.py) must fail
too. A proof that passes on a broken router would be vacuous: this is how we know it isn't.
"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
MC = os.path.dirname(HERE)

# name: (file, old, new, proof tasks that must fail, sim cases that must fail)
MUTANTS = {
    # wormhole broken: an output lets go after any flit, not the packet's last one
    "worm_any": ("noc_router.sv",
                 "end else if (locked[o] && xfer[o] && out_flit[o][32])",
                 "end else if (locked[o] && xfer[o])",
                 ["router:prove_mid", "mesh:bmc_2x2"], ["uniform_4x4"]),
    # Y before X: packets turn from north/south onto east/west (the turn that allows cycles)
    "yx_route": ("noc_pkg.sv",
                 "        if (dx > x)      return 3'(P_E);\n        else if (dx < x) return 3'(P_W);\n"
                 "        else if (dy > y) return 3'(P_S);\n        else if (dy < y) return 3'(P_N);",
                 "        if (dy > y)      return 3'(P_S);\n        else if (dy < y) return 3'(P_N);\n"
                 "        else if (dx > x) return 3'(P_E);\n        else if (dx < x) return 3'(P_W);",
                 ["router:prove_mid"], []),
    # a flit dropped: the head pops when offered, whether or not the next router took it
    "pop_offer": ("noc_router.sv",
                  "if (xfer[o]) pop = pop | sel_oh[o];",
                  "if (out_valid[o]) pop = pop | sel_oh[o];",
                  ["router:prove_corner", "mesh:bmc_2x2"], ["uniform_4x4"]),
    # buffer overrun: ready even when full
    "overrun": ("noc_router.sv",
                "in_ready[i] = cnt[i] != (AW+1)'(DEPTH);",
                "in_ready[i] = cnt[i] != (AW+1)'(DEPTH + 1);",
                ["router:prove_corner"], []),
    # the winner isn't held while the next router is full: what an output offers can change
    "no_hold": ("noc_router.sv",
                "locked[o]   <= !(xfer[o] && out_flit[o][32]);",
                "locked[o]   <= xfer[o] && !out_flit[o][32];",
                ["router:prove_mid"], []),
    # body flits taken for headers
    "no_mid": ("noc_router.sv",
               "mid[i] <= !head[i][32];",
               "mid[i] <= 1'b0;",
               ["router:prove_corner", "mesh:bmc_2x2"], ["uniform_4x4"]),
    # fixed priority instead of round robin: a busy input can starve the others forever
    "fixed_prio": ("noc_router.sv",
                   "rr[o]       <= (win[o] == 3'd4) ? 3'd0 : win[o] + 3'd1;",
                   "rr[o]       <= 3'd0;",
                   ["router:prove_mid"], []),
    # ---- the network interface (ni/ni.sby) ----
    # last set one word early: the packet is cut short and the next one starts mid-packet
    "ni_last": ("noc_ni.sv",
                ": {ptr == txn - 1'b1, tx_mem[ptr[TA-1:0]]};",
                ": {ptr == txn - 2'd2, tx_mem[ptr[TA-1:0]]};",
                ["ni:prove"], []),
    # a destination one past the edge accepted (the router would never deliver it: E3 broken)
    "ni_dest": ("noc_ni.sv",
                "assign bad_dest = 32'(dat_w[31:28]) >= W ||",
                "assign bad_dest = 32'(dat_w[31:28]) > W ||",
                ["ni:prove"], []),
    # a flit counted as sent whether or not the router took it
    "ni_noready": ("noc_ni.sv",
                   "if (busy && inj_ready) begin",
                   "if (busy) begin",
                   ["ni:prove"], []),
    # the header's len one short
    "ni_len": ("noc_ni.sv",
               "4'(X), 4'(Y), 8'(txn), dat_w[7:0]};",
               "4'(X), 4'(Y), 8'(txn - 1'b1), dat_w[7:0]};",
               ["ni:prove"], []),
    # the receive FIFO takes a word when full (one is overwritten)
    "ni_overrun": ("noc_fifo.sv",
                   "assign do_push = push && !full;",
                   "assign do_push = push;",
                   ["ni:prove"], []),
    # the FIFO's output register refilled while it still holds a word nobody read
    "ni_refill": ("noc_fifo.sv",
                  "assign rd      = n != '0 && (!ov || do_pop);",
                  "assign rd      = n != '0;",
                  ["ni:prove"], []),
}


def run_proof(rtl, task):
    d, t = task.split(":")
    work = tempfile.mkdtemp(prefix="mut_")
    os.makedirs(os.path.join(work, d))
    for x in os.listdir(os.path.join(HERE, d)):          # the .sby and harness only
        if x.endswith((".sby", ".sv")):
            shutil.copy(os.path.join(HERE, d, x), os.path.join(work, d))
    sby = os.path.join(work, d, d + ".sby")
    txt = open(sby).read().replace("../../rtl/", rtl + "/")
    open(sby, "w").write(txt)
    r = subprocess.run(["sby", "-f", d + ".sby", t], cwd=os.path.join(work, d),
                       capture_output=True, text=True, timeout=3600)
    out = r.stdout
    shutil.rmtree(work, ignore_errors=True)
    # ABC finds the failure but sby can't turn its trace into a witness (an AssertionError in
    # the engine): "returned FAIL" is the verdict either way
    if "DONE (FAIL" in out or "returned FAIL" in out:
        return "FAIL"
    if "DONE (PASS" in out:
        return "PASS"
    return "?" + "\n".join(l for l in out.splitlines() if "rror" in l)[-300:]


def run_sim(rtl, case):
    env = dict(os.environ, NOC_RTL=rtl, NOC_OBJ="obj_mut")
    r = subprocess.run([sys.executable, "-m", "pytest", "-q", "-x",
                        os.path.join(MC, "dv", "test_noc.py"), "-k", "%s and 1" % case],
                       capture_output=True, text=True, env=env, timeout=3600)
    return "FAIL" if r.returncode else "PASS"


def main():
    names = [a for a in sys.argv[1:] if not a.startswith("-")] or list(MUTANTS)
    sim = "--sim" in sys.argv
    bad = 0
    for n in names:
        f, old, new, proofs, cases = MUTANTS[n]
        rtl = tempfile.mkdtemp(prefix="mutrtl_")
        for x in os.listdir(os.path.join(MC, "rtl")):
            shutil.copy(os.path.join(MC, "rtl", x), rtl)
        p = os.path.join(rtl, f)
        src = open(p).read()
        assert src.count(old) == 1, "%s: text not found once in %s" % (n, f)
        open(p, "w").write(src.replace(old, new))
        res = [(t, run_proof(rtl, t)) for t in proofs]
        if sim:
            res += [("sim:" + c, run_sim(rtl, c)) for c in cases]
        ok = all(r == "FAIL" for _, r in res)
        bad += not ok
        print("%-11s %s  %s" % (n, "caught" if ok else "MISSED", "  ".join("%s=%s" % x for x in res)), flush=True)
        shutil.rmtree(rtl, ignore_errors=True)
    print("%d of %d mutants caught" % (len(names) - bad, len(names)))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
