#!/usr/bin/env python3
"""Break the SAT solver's decision queue on purpose and check the proof notices.

    python3 sat/formal/mutate.py               every mutant
    python3 sat/formal/mutate.py stale_sstamp  one

Each mutant is one small edit to a copy of sat/rtl. The named proof tasks run on the copy and
must FAIL: a proof that passes on a broken queue would be vacuous. Uses the yosys-abc of
study/timing/setup.sh (ABC=... to point elsewhere).
"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SAT = os.path.dirname(HERE)
ABC = os.environ.get("ABC", os.path.expanduser("~/fpga-tools/yosys/yosys-abc"))

# name: (file, old, new, proof tasks that must fail)
MUTANTS = {
    # the bug this proof found: bumping search while it is assigned leaves sstamp at its old stamp
    "stale_sstamp": ("sat_vmtf.sv", "if (!va || v == search) begin", "if (!va) begin", ["vmtf:prove"]),
    # an unassign moves search to an older variable instead of a newer one
    "ua_wrong_way": ("sat_vmtf.sv", "if (ua_q && sm_rd > sstamp)", "if (ua_q && sm_rd < sstamp)", ["vmtf:prove"]),
    # the walk takes search's variable without looking at whether it is assigned
    "pick_assigned": ("sat_vmtf.sv", "                if (!val_rd[1]) begin\n", "                if (1'b1) begin\n",
                      ["vmtf:prove"]),
    # bumping the first variable doesn't move first on
    "first_stays": ("sat_vmtf.sv", "if (pv == '0) first <= nx;", ";", ["vmtf:prove"]),
    # renumbering gives search's copy the stamp of the variable before it
    "renum_sstamp": ("sat_vmtf.sv", "if (rn_u == search) sstamp <= rn_k + 1'b1;",
                     "if (rn_u == search) sstamp <= rn_k;", ["vmtf:prove"]),
    # after renumbering the newest stamp is one short (the bumped variable ties with the last)
    "renum_enq": ("sat_vmtf.sv", "if (nx_rd == '0) begin enq <= rn_k; st <= S_BX2; end",
                  "if (nx_rd == '0) begin enq <= rn_k - 1'b1; st <= S_BX2; end", ["vmtf:prove"]),
    # an unassigned bumped variable doesn't become search
    "bump_no_search": ("sat_vmtf.sv", "if (!va || v == search) begin search <= v; sstamp <= enq; end",
                       "if (v == search) begin search <= v; sstamp <= enq; end", ["vmtf:prove"]),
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


def main():
    names = [a for a in sys.argv[1:] if not a.startswith("-")] or list(MUTANTS)
    abcd = tempfile.mkdtemp(prefix="abc_")
    os.symlink(ABC, os.path.join(abcd, "yosys-abc"))
    os.environ["PATH"] = abcd + os.pathsep + os.environ["PATH"]
    bad = 0
    for n in names:
        f, old, new, proofs = MUTANTS[n]
        rtl = tempfile.mkdtemp(prefix="mutrtl_")
        for x in os.listdir(os.path.join(SAT, "rtl")):
            shutil.copy(os.path.join(SAT, "rtl", x), rtl)
        p = os.path.join(rtl, f)
        src = open(p).read()
        assert src.count(old) == 1, "%s: text not found once in %s" % (n, f)
        open(p, "w").write(src.replace(old, new))
        res = [(t, run_proof(rtl, t)) for t in proofs]
        ok = all(r == "FAIL" for _, r in res)
        bad += not ok
        print("%-15s %s  %s" % (n, "caught" if ok else "MISSED", "  ".join("%s=%s" % x for x in res)), flush=True)
        shutil.rmtree(rtl, ignore_errors=True)
    print("%d of %d mutants caught" % (len(names) - bad, len(names)))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
